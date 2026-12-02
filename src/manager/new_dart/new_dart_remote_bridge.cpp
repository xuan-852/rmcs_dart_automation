#include <atomic>
#include <cstdint>
#include <optional>
#include <string>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// DartAgentRemoteBridge
//   新镖架遥控器桥：将 DR16 拨杆边沿按规则表翻为 /dart/manager/command。
//
//   键位：
//     左 UP    + 右 MID           手动（发出 "stop" 中止运行中任务回 IDLE）
//     左右双下                    急停（发出 "cancel"，硬件层 NaN 急停 + DartAgent 锁 ERROR）
//     左 DOWN → MID               recover（解锁 ERROR + 清发射计数 + 自动归零）
//     左 MID  + 右 MID → DOWN     发射准备 ⇄ 取消准备（toggle）
//     左 MID  + 右 MID → UP       发射
//     左 MID  + 右 MID + 旋钮 DOWN 保持 3s → 底盘 4z 寻底+调平 ("dart-chassis-level")
//     ROS 话题 /chassis/calibrate /chassis/leveling → 分别触发标零 / 调平
// ═════════════════════════════════════════════════════════════════════════════
class DartAgentRemoteBridge
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    DartAgentRemoteBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/remote/switch/left", switch_left_, false);
        register_input("/remote/switch/right", switch_right_, false);
        register_input("/remote/rotary_knob_switch", rotary_knob_switch_, false);

        register_output("/dart/manager/command", command_output_, std::string{});

        calibrate_subscription_ = this->create_subscription<std_msgs::msg::Int32>(
            "/chassis/calibrate", rclcpp::QoS{0},
            [this](std_msgs::msg::Int32::UniquePtr msg) {
                (void)msg;
                chassis_zero_calibrate_pending_.store(true, std::memory_order_relaxed);
            });
        leveling_subscription_ = this->create_subscription<std_msgs::msg::Int32>(
            "/chassis/leveling", rclcpp::QoS{0},
            [this](std_msgs::msg::Int32::UniquePtr msg) {
                (void)msg;
                chassis_level_pending_.store(true, std::memory_order_relaxed);
            });
        carriage_home_subscription_ = this->create_subscription<std_msgs::msg::Int32>(
            "/carriage/home", rclcpp::QoS{0},
            [this](std_msgs::msg::Int32::UniquePtr msg) {
                (void)msg;
                carriage_home_pending_.store(true, std::memory_order_relaxed);
            });
    }

    DartAgentRemoteBridge(const DartAgentRemoteBridge&) = delete;
    DartAgentRemoteBridge& operator=(const DartAgentRemoteBridge&) = delete;
    DartAgentRemoteBridge(DartAgentRemoteBridge&&) = delete;
    DartAgentRemoteBridge& operator=(DartAgentRemoteBridge&&) = delete;

    ~DartAgentRemoteBridge() override = default;

    void before_updating() override {
        if (!switch_left_.ready()) {
            switch_left_.make_and_bind_directly(rmcs_msgs::Switch::UNKNOWN);
            RCLCPP_WARN(get_logger(), "Failed to fetch \"/remote/switch/left\". Set to UNKNOWN.");
        }
        if (!switch_right_.ready()) {
            switch_right_.make_and_bind_directly(rmcs_msgs::Switch::UNKNOWN);
            RCLCPP_WARN(get_logger(), "Failed to fetch \"/remote/switch/right\". Set to UNKNOWN.");
        }
        if (!rotary_knob_switch_.ready()) {
            rotary_knob_switch_.make_and_bind_directly(rmcs_msgs::Switch::UNKNOWN);
            RCLCPP_WARN(
                get_logger(), "Failed to fetch \"/remote/rotary_knob_switch\". Set to UNKNOWN.");
        }

        RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] 键位：");
        RCLCPP_INFO(get_logger(), "  manual  : left=UP         right=MID (发 stop 中止任务回 IDLE)");
        RCLCPP_INFO(get_logger(), "  recover : left=DOWN->MID  (解锁 ERROR 并触发 dart-init)");
        RCLCPP_INFO(get_logger(), "  prepare : left=MID        right=MID->DOWN (toggle cancel)");
        RCLCPP_INFO(get_logger(), "  fire    : left=MID        right=MID->UP");
        RCLCPP_INFO(get_logger(), "  4z调平  : left=MID right=MID 旋钮DOWN按住3s 或 /chassis/{calibrate,leveling}");
        RCLCPP_INFO(get_logger(), "  弹舱归零 : left=MID right=MID 发 /carriage/home");
        RCLCPP_INFO(get_logger(), "  双下     : left=DOWN       right=DOWN (发 cancel 锁 ERROR + 硬件 NaN 急停)");
    }

    void update() override {
        using rmcs_msgs::Switch;

        *command_output_ = std::string{};

        const auto left = *switch_left_;
        const auto right = *switch_right_;

        if (left == Switch::DOWN && right == Switch::DOWN) {
            *command_output_ = "cancel";
            prepare_armed_ = false;
            rotary_hold_ticks_ = 0;
        } else if (left == Switch::UP) {
            if (right == Switch::MIDDLE)
                *command_output_ = "stop";
            prepare_armed_ = false;
            rotary_hold_ticks_ = 0;
        } else if (
            left == Switch::UNKNOWN || right == Switch::UNKNOWN || prev_left_ == Switch::UNKNOWN
            || prev_right_ == Switch::UNKNOWN) {
            // 接收机断联或上电首帧：只更新历史状态，不触发边沿任务
            prepare_armed_ = false;
            rotary_hold_ticks_ = 0;
        } else {
            bool rule_triggered = false;
            for (const auto& rule : kRules) {
                const bool hit = (!rule.prev_left || *rule.prev_left == prev_left_)
                              && (!rule.left || *rule.left == left)
                              && (!rule.prev_right || *rule.prev_right == prev_right_)
                              && (!rule.right || *rule.right == right);
                if (!hit)
                    continue;

                prepare_armed_ = rule.toggles_prepare ? !prepare_armed_ : false;
                const char* cmd = (rule.toggles_prepare && !prepare_armed_) ? rule.cmd_off : rule.cmd_on;
                *command_output_ = std::string{cmd};
                RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"%s\"", cmd);
                rule_triggered = true;
                break;
            }

            if (left == Switch::MIDDLE && right == Switch::MIDDLE
                && *rotary_knob_switch_ == Switch::DOWN) {
                ++rotary_hold_ticks_;
            } else {
                rotary_hold_ticks_ = 0;
            }

            if (!rule_triggered) {
                if (chassis_zero_calibrate_pending_.exchange(false, std::memory_order_relaxed)) {
                    *command_output_ = "dart-chassis-zero-calibrate";
                    RCLCPP_INFO(
                        get_logger(), "[DartAgentRemoteBridge] -> \"dart-chassis-zero-calibrate\"");
                } else if (chassis_level_pending_.exchange(false, std::memory_order_relaxed)) {
                    *command_output_ = "dart-chassis-level";
                    RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"dart-chassis-level\"");
                } else if (carriage_home_pending_.exchange(false, std::memory_order_relaxed)) {
                    *command_output_ = "dart-carriage-home";
                    RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"dart-carriage-home\"");
                } else if (rotary_hold_ticks_ == kRotaryLevelHoldTicks) {
                    *command_output_ = "dart-chassis-level";
                    RCLCPP_INFO(
                        get_logger(),
                        "[DartAgentRemoteBridge] rotary hold 3s -> \"dart-chassis-level\"");
                }
            }
        }

        prev_left_ = left;
        prev_right_ = right;
    }

private:
    struct SwitchRule {
        std::optional<rmcs_msgs::Switch> prev_left;
        std::optional<rmcs_msgs::Switch> left;
        std::optional<rmcs_msgs::Switch> prev_right;
        std::optional<rmcs_msgs::Switch> right;
        bool toggles_prepare;
        const char* cmd_on;
        const char* cmd_off;
    };

    static constexpr SwitchRule kRules[] = {
        {rmcs_msgs::Switch::DOWN,   rmcs_msgs::Switch::MIDDLE, std::nullopt,               std::nullopt,               false, "recover",             nullptr},
        {rmcs_msgs::Switch::MIDDLE, rmcs_msgs::Switch::MIDDLE, rmcs_msgs::Switch::MIDDLE,  rmcs_msgs::Switch::DOWN,    true,  "dart-launch-prepare", "dart-launch-cancel"},
        {rmcs_msgs::Switch::MIDDLE, rmcs_msgs::Switch::MIDDLE, rmcs_msgs::Switch::MIDDLE,  rmcs_msgs::Switch::UP,      false, "dart-fire",           nullptr},
    };

    static constexpr uint32_t kRotaryLevelHoldTicks = 3000;

    rmcs_msgs::Switch prev_left_{rmcs_msgs::Switch::UNKNOWN};
    rmcs_msgs::Switch prev_right_{rmcs_msgs::Switch::UNKNOWN};
    bool prepare_armed_{false};
    uint32_t rotary_hold_ticks_{0};

    std::atomic_bool chassis_zero_calibrate_pending_{false};
    std::atomic_bool chassis_level_pending_{false};
    std::atomic_bool carriage_home_pending_{false};

    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> rotary_knob_switch_;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr leveling_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr carriage_home_subscription_;

    OutputInterface<std::string> command_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::DartAgentRemoteBridge, rmcs_executor::Component)
