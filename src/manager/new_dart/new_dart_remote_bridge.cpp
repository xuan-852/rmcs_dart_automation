#include <atomic>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// DartAgentRemoteBridge
//   新镖架三层遥控器桥（DR16 拨杆 + 调试 ROS 话题 → /dart/manager/command）：
//     - 左 UP   （手动层）：所有右档位均为手动控制，Bridge 发 "stop" 中止自动任务回 IDLE
//     - 左 MID  （执行层）：切入时不主动触发；根据 bridge_mode 执行比赛动作或弹舱测试
//     - 左 DOWN （安全层）：
//         DOWN + DOWN       → 急停（"cancel"，锁 ERROR + 硬件 NaN 断电）
//         离开 DOWN+DOWN    → 解锁（"recover"，只清 ERROR 回 IDLE，不动电机）
//         DOWN + (MID → UP) → 归零/初始化（match→dart-init；carriage_test→dart-carriage-home）
// ═════════════════════════════════════════════════════════════════════════════
class DartAgentRemoteBridge
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    DartAgentRemoteBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        load_parameters();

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
        carriage_goto_subscription_ = this->create_subscription<std_msgs::msg::Int64>(
            "/carriage/goto", rclcpp::QoS{0},
            [this](std_msgs::msg::Int64::UniquePtr msg) {
                pending_carriage_goto_target_.store(msg->data, std::memory_order_relaxed);
                carriage_goto_pending_.store(true, std::memory_order_release);
            });
    }

    DartAgentRemoteBridge(const DartAgentRemoteBridge&) = delete;
    DartAgentRemoteBridge& operator=(const DartAgentRemoteBridge&) = delete;
    DartAgentRemoteBridge(DartAgentRemoteBridge&&) = delete;
    DartAgentRemoteBridge& operator=(DartAgentRemoteBridge&&) = delete;

    ~DartAgentRemoteBridge() override = default;

    void before_updating() override {
        bind_or(switch_left_, rmcs_msgs::Switch::UNKNOWN, "/remote/switch/left");
        bind_or(switch_right_, rmcs_msgs::Switch::UNKNOWN, "/remote/switch/right");
        bind_or(rotary_knob_switch_, rmcs_msgs::Switch::UNKNOWN, "/remote/rotary_knob_switch");
        log_keymap();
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
    enum class BridgeMode { kMatch, kCarriageTest };

    static constexpr uint32_t kRotaryLevelHoldTicks = 3000;

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to UNKNOWN.", name);
    }

    void load_parameters() {
        std::string mode = "match";
        get_parameter_or("bridge_mode", mode, std::string{"match"});
        if (mode == "match") {
            bridge_mode_ = BridgeMode::kMatch;
        } else if (mode == "carriage_test") {
            bridge_mode_ = BridgeMode::kCarriageTest;
        } else {
            RCLCPP_ERROR(
                get_logger(),
                "[DartAgentRemoteBridge] unknown bridge_mode=\"%s\" (expected match | carriage_test)",
                mode.c_str());
            throw std::invalid_argument("unknown bridge_mode: " + mode);
        }

        get_parameter_or("carriage_test_auto_return_on_mid", auto_return_on_mid_, true);
    }

    void log_keymap() const {
        RCLCPP_INFO(
            get_logger(), "[DartAgentRemoteBridge] mode=%s, auto_return_on_mid=%s",
            bridge_mode_ == BridgeMode::kMatch ? "match" : "carriage_test",
            auto_return_on_mid_ ? "true" : "false");
        RCLCPP_INFO(get_logger(), "  [左 UP  ] 手动层 : 摇杆手控（发 stop 中止自动任务回 IDLE）");
        RCLCPP_INFO(get_logger(), "  [左 DOWN] 安全层 : 双下=急停 | 离开双下=解锁回IDLE | 右MID->UP=%s",
            bridge_mode_ == BridgeMode::kMatch ? "dart-init" : "dart-carriage-home");
        if (bridge_mode_ == BridgeMode::kMatch) {
            RCLCPP_INFO(get_logger(), "  [左 MID ] 执行层 : 右MID->DOWN=准备/取消 | 右MID->UP=发射");
        } else {
            RCLCPP_INFO(
                get_logger(),
                "  [左 MID ] 测试层 : 右MID->UP=回上次目标 | 右MID->DOWN=回零(0) | "
                "话题 /carriage/{home,goto}");
        }
        RCLCPP_INFO(
            get_logger(),
            "  [旋钮/话题] left/right=MID 旋钮DOWN按住3s=4z调平 | /chassis/{calibrate,leveling}");
    }

    void process_switches(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;

        // 1. 双下急停：最高优先级，清除自动运行目标避免复电乱跑
        if (left == Switch::DOWN && right == Switch::DOWN) {
            reset_auto_session(/*clear_goto_memory=*/true);
            *command_output_ = "cancel";
            return;
        }

        // 2. 手动层（左 UP）：中止自动任务（保留上次 GOTO 目标，便于 carriage_test 切回自动）
        if (left == Switch::UP) {
            reset_auto_session(/*clear_goto_memory=*/false);
            *command_output_ = "stop";
            return;
        }

        // 3. 遥控断联或上电首帧：只更新历史状态，不触发任何边沿
        if (is_link_lost_or_first_frame(left, right)) {
            reset_auto_session(/*clear_goto_memory=*/true);
            return;
        }

        // 4. 离开双下急停：仅解锁 ERROR 回 IDLE，绝不顺带自动跑电机
        if (prev_left_ == Switch::DOWN && prev_right_ == Switch::DOWN) {
            reset_auto_session(/*clear_goto_memory=*/true);
            emit_command("recover");
            return;
        }

        // 5. 安全与标定层（左 DOWN）：仅处理 右 MID->UP 归零/初始化，屏蔽执行区指令
        if (left == Switch::DOWN) {
            rotary_hold_ticks_ = 0;
            if (prev_right_ == Switch::MIDDLE && right == Switch::UP) {
                reset_auto_session(/*clear_goto_memory=*/true);
                emit_command(
                    bridge_mode_ == BridgeMode::kMatch ? "dart-init" : "dart-carriage-home");
            }
            return;
        }

        // 6. 自动执行层（左 MIDDLE）
        if (bridge_mode_ == BridgeMode::kMatch) {
            if (handle_match_edges(right))
                return;
        } else if (handle_carriage_test_edges(right)) {
            return;
        }

        handle_debug_triggers(left, right);
    }

    bool handle_match_edges(rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;
        if (prev_right_ == Switch::MIDDLE && right == Switch::DOWN) {
            prepare_armed_ = !prepare_armed_;
            emit_command(prepare_armed_ ? "dart-launch-prepare" : "dart-launch-cancel");
            return true;
        }
        if (prev_right_ == Switch::MIDDLE && right == Switch::UP) {
            prepare_armed_ = false;
            emit_command("dart-fire");
            return true;
        }
        return false;
    }

    bool handle_carriage_test_edges(rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;
        if (prev_left_ == Switch::UP && right == Switch::MIDDLE && auto_return_on_mid_
            && has_carriage_goto_) {
            emit_carriage_goto(last_carriage_goto_);
            return true;
        }
        if (prev_right_ == Switch::MIDDLE && right == Switch::UP && has_carriage_goto_) {
            emit_carriage_goto(last_carriage_goto_);
            return true;
        }
        if (prev_right_ == Switch::MIDDLE && right == Switch::DOWN) {
            emit_carriage_goto(0);
            return true;
        }
        return false;
    }

    void handle_debug_triggers(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        if (carriage_goto_pending_.exchange(false, std::memory_order_acquire)) {
            last_carriage_goto_ = pending_carriage_goto_target_.load(std::memory_order_relaxed);
            has_carriage_goto_ = true;
            emit_carriage_goto(last_carriage_goto_);
            return;
        }
        if (carriage_home_pending_.exchange(false, std::memory_order_relaxed)) {
            has_carriage_goto_ = false;
            emit_command("dart-carriage-home");
            return;
        }
        if (chassis_zero_calibrate_pending_.exchange(false, std::memory_order_relaxed)) {
            emit_command("dart-chassis-zero-calibrate");
            return;
        }
        if (chassis_level_pending_.exchange(false, std::memory_order_relaxed)) {
            emit_command("dart-chassis-level");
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

    void reset_auto_session(bool clear_goto_memory) {
        prepare_armed_ = false;
        rotary_hold_ticks_ = 0;
        chassis_zero_calibrate_pending_.store(false, std::memory_order_relaxed);
        chassis_level_pending_.store(false, std::memory_order_relaxed);
        carriage_home_pending_.store(false, std::memory_order_relaxed);
        carriage_goto_pending_.store(false, std::memory_order_relaxed);
        if (clear_goto_memory)
            has_carriage_goto_ = false;
    }

    void emit_carriage_goto(int64_t target) {
        emit_command("dart-carriage-goto:" + std::to_string(target));
    }

    void emit_command(std::string_view cmd) {
        *command_output_ = std::string{cmd};
        RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"%s\"", command_output_->c_str());
    }

    BridgeMode bridge_mode_{BridgeMode::kMatch};
    bool auto_return_on_mid_{true};

    rmcs_msgs::Switch prev_left_{rmcs_msgs::Switch::UNKNOWN};
    rmcs_msgs::Switch prev_right_{rmcs_msgs::Switch::UNKNOWN};
    bool prepare_armed_{false};
    uint32_t rotary_hold_ticks_{0};
    int64_t last_carriage_goto_{0};
    bool has_carriage_goto_{false};

    std::atomic_bool chassis_zero_calibrate_pending_{false};
    std::atomic_bool chassis_level_pending_{false};
    std::atomic_bool carriage_home_pending_{false};
    std::atomic_bool carriage_goto_pending_{false};
    std::atomic<int64_t> pending_carriage_goto_target_{0};

    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> rotary_knob_switch_;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr calibrate_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr leveling_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr carriage_home_subscription_;
    rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr carriage_goto_subscription_;

    OutputInterface<std::string> command_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::DartAgentRemoteBridge, rmcs_executor::Component)
