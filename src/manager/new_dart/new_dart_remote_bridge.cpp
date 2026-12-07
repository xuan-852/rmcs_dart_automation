#include <atomic>
#include <cstdint>
#include <string>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// DartAgentRemoteBridge
//   新镖架遥控器桥：将 DR16 拨杆边沿与调试 ROS 话题翻为 /dart/manager/command。
//
//   键位：
//     左 UP                      手动（发出 "stop" 中止运行中任务回 IDLE）
//     左右双下                    急停（发出 "cancel"，硬件层 NaN 急停 + DartAgent 锁 ERROR）
//     左 DOWN → MID               recover（解锁 ERROR + 清发射计数 + 自动归零）
//     左 MID  + 右 MID → DOWN     发射准备 ⇄ 取消准备（toggle）
//     左 MID  + 右 MID → UP       发射
//     左 MID  + 右 MID + 旋钮 DOWN 保持 3s → 底盘 4z 寻底+调平 ("dart-chassis-level")
//     ROS 话题 /chassis/calibrate /chassis/leveling /carriage/home → 触发单步调试任务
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
        RCLCPP_INFO(get_logger(), "  manual  : left=UP         (发 stop 中止任务回 IDLE)");
        RCLCPP_INFO(get_logger(), "  recover : left=DOWN->MID  (解锁 ERROR 并触发 dart-init)");
        RCLCPP_INFO(get_logger(), "  prepare : left=MID        right=MID->DOWN (toggle cancel)");
        RCLCPP_INFO(get_logger(), "  fire    : left=MID        right=MID->UP");
        RCLCPP_INFO(get_logger(), "  4z调平  : left=MID right=MID 旋钮DOWN按住3s 或 /chassis/{calibrate,leveling}");
        RCLCPP_INFO(get_logger(), "  弹舱归零 : left=MID right=MID 发 /carriage/home");
        RCLCPP_INFO(get_logger(), "  双下     : left=DOWN       right=DOWN (发 cancel 锁 ERROR + 硬件 NaN 急停)");
    }

    void update() override {
        const auto left = *switch_left_;
        const auto right = *switch_right_;

        *command_output_ = std::string{};
        process_switches(left, right);

        prev_left_ = left;
        prev_right_ = right;
    }

private:
    void process_switches(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;

        // 1. 双下急停：最高优先级
        if (left == Switch::DOWN && right == Switch::DOWN) {
            clear_auto_state();
            *command_output_ = "cancel";
            return;
        }

        // 2. 手动档（左 UP，含 UP+MID 和 UP+DOWN）：中止自动任务回 IDLE
        if (left == Switch::UP) {
            clear_auto_state();
            *command_output_ = "stop";
            return;
        }

        // 3. 遥控断联或上电首帧：只更新历史状态，不触发任何边沿
        if (is_link_lost_or_first_frame(left, right)) {
            clear_auto_state();
            return;
        }

        // 4. 拨杆边沿命令（一眼看全，不用跳去别的函数）
        if (detect_recover(left)) {
            prepare_armed_ = false;
            emit_command("recover");
            return;
        }
        if (detect_carriage_home(left, right)) {
            prepare_armed_ = false;
            emit_command("dart-carriage-home");
            return;
        }
        if (detect_prepare_toggle(left, right)) {
            prepare_armed_ = !prepare_armed_;
            emit_command(prepare_armed_ ? "dart-launch-prepare" : "dart-launch-cancel");
            return;
        }
        if (detect_fire(left, right)) {
            prepare_armed_ = false;
            emit_command("dart-fire");
            return;
        }

        // 5. ROS 调试话题与旋钮长按触发
        if (chassis_zero_calibrate_pending_.exchange(false, std::memory_order_relaxed)) {
            emit_command("dart-chassis-zero-calibrate");
            return;
        }
        if (chassis_level_pending_.exchange(false, std::memory_order_relaxed)) {
            emit_command("dart-chassis-level");
            return;
        }
        if (carriage_home_pending_.exchange(false, std::memory_order_relaxed)) {
            emit_command("dart-carriage-home");
            return;
        }
        if (check_rotary_level_hold(left, right)) {
            emit_command("dart-chassis-level");
        }
    }

    bool is_link_lost_or_first_frame(rmcs_msgs::Switch left, rmcs_msgs::Switch right) const {
        using rmcs_msgs::Switch;
        return left == Switch::UNKNOWN || right == Switch::UNKNOWN
            || prev_left_ == Switch::UNKNOWN || prev_right_ == Switch::UNKNOWN;
    }

    bool detect_recover(rmcs_msgs::Switch left) const {
        return prev_left_ == rmcs_msgs::Switch::DOWN && left == rmcs_msgs::Switch::MIDDLE;
    }

    bool detect_carriage_home(rmcs_msgs::Switch left, rmcs_msgs::Switch right) const {
        using rmcs_msgs::Switch;
        return prev_left_ == Switch::UP && left == Switch::MIDDLE && right == Switch::MIDDLE;
    }

    bool detect_prepare_toggle(rmcs_msgs::Switch left, rmcs_msgs::Switch right) const {
        using rmcs_msgs::Switch;
        return left == Switch::MIDDLE && prev_right_ == Switch::MIDDLE && right == Switch::DOWN;
    }

    bool detect_fire(rmcs_msgs::Switch left, rmcs_msgs::Switch right) const {
        using rmcs_msgs::Switch;
        return left == Switch::MIDDLE && prev_right_ == Switch::MIDDLE && right == Switch::UP;
    }

    bool check_rotary_level_hold(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;
        if (left == Switch::MIDDLE && right == Switch::MIDDLE
            && *rotary_knob_switch_ == Switch::DOWN) {
            ++rotary_hold_ticks_;
        } else {
            rotary_hold_ticks_ = 0;
        }
        return rotary_hold_ticks_ == kRotaryLevelHoldTicks;
    }

    void clear_auto_state() {
        prepare_armed_ = false;
        rotary_hold_ticks_ = 0;
        chassis_zero_calibrate_pending_.store(false, std::memory_order_relaxed);
        chassis_level_pending_.store(false, std::memory_order_relaxed);
        carriage_home_pending_.store(false, std::memory_order_relaxed);
    }

    void emit_command(const char* cmd) {
        *command_output_ = std::string{cmd};
        RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"%s\"", cmd);
    }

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
