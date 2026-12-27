#include <atomic>
#include <cstdint>
#include <string>
#include <string_view>

#include <mutex>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// DartAgentRemoteBridge
//   新镖架遥控器桥（DR16 拨杆 + 调试 ROS 话题 → /dart/manager/command）：
//     - 左 UP   （手动层）：所有右档位均为手动控制，Bridge 发 "stop" 中止自动任务回 IDLE
//     - 左 MID  （执行层）：同步带两段控制
//         右 MID->DOWN → "dart-belt-down"（同步带下拉到扳机位）
//         右 MID->UP   → "dart-belt-up"  （同步带推回顶位）
//     - 左 DOWN （安全层）：
//         DOWN + DOWN       → 急停（"cancel"，锁 ERROR + 硬件 NaN 断电）
//         离开 DOWN+DOWN    → 解锁（"recover"，只清 ERROR 回 IDLE，不动电机）
//         DOWN + (MID → UP) → 初始化（"dart-init"：皮带+弹舱归零，弹舱停在离开关停靠位）
//     - 话题调试通道（任何档位均可）：/carriage/goto:N、/carriage/home、
//         /chassis/{calibrate,leveling}；左MID+右MID 旋钮DOWN按住3s = 4z 调平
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
        carriage_goto_subscription_ = this->create_subscription<std_msgs::msg::Int64>(
            "/carriage/goto", rclcpp::QoS{0},
            [this](std_msgs::msg::Int64::UniquePtr msg) {
                pending_carriage_goto_target_.store(msg->data, std::memory_order_relaxed);
                carriage_goto_pending_.store(true, std::memory_order_release);
            });
        agent_command_subscription_ = this->create_subscription<std_msgs::msg::String>(
            "/dart/agent/command", rclcpp::QoS{10},
            [this](std_msgs::msg::String::UniquePtr msg) {
                std::lock_guard<std::mutex> lock(pending_cmd_mutex_);
                pending_external_cmd_ = msg->data;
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

        // 台架 ROS 字符串命令优先于单帧拨杆输出；发一帧后下一帧自动恢复空串以便重复触发同命令
        {
            std::lock_guard<std::mutex> lock(pending_cmd_mutex_);
            if (!pending_external_cmd_.empty()) {
                *command_output_ = pending_external_cmd_;
                RCLCPP_INFO(
                    get_logger(), "[DartAgentRemoteBridge] ROS -> \"%s\"", command_output_->c_str());
                pending_external_cmd_.clear();
            }
        }

        prev_left_ = left;
        prev_right_ = right;
    }

private:
    static constexpr uint32_t kRotaryLevelHoldTicks = 3000;

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to UNKNOWN.", name);
    }

    void log_keymap() const {
        RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] 键位：");
        RCLCPP_INFO(get_logger(), "  [左 UP  ] 手动层 : 摇杆手控（发 stop 中止自动任务回 IDLE）");
        RCLCPP_INFO(
            get_logger(),
            "  [左 MID ] 执行层 : 右MID->DOWN=同步带下拉 | 右MID->UP=同步带回顶");
        RCLCPP_INFO(
            get_logger(),
            "  [左 DOWN] 安全层 : 双下=急停 | 离开双下=解锁回IDLE | 右MID->UP=dart-init");
        RCLCPP_INFO(
            get_logger(),
            "  [旋钮/话题] 左/右MID 旋钮DOWN按住3s=4z调平 | /carriage/{goto,home} | "
            "/chassis/{calibrate,leveling}");
    }

    void process_switches(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;

        // 1. 双下急停：最高优先级，清除自动运行目标避免复电乱跑
        if (left == Switch::DOWN && right == Switch::DOWN) {
            reset_auto_session();
            *command_output_ = "cancel";
            return;
        }

        // 2. 手动层（左 UP）：中止自动任务
        if (left == Switch::UP) {
            reset_auto_session();
            *command_output_ = "stop";
            return;
        }

        // 3. 遥控断联或上电首帧：只更新历史状态，不触发任何边沿
        if (is_link_lost_or_first_frame(left, right)) {
            reset_auto_session();
            return;
        }

        // 4. 离开双下急停：仅解锁 ERROR 回 IDLE，绝不顺带自动跑电机
        if (prev_left_ == Switch::DOWN && prev_right_ == Switch::DOWN) {
            reset_auto_session();
            emit_command("recover");
            return;
        }

        // 5. 安全与标定层（左 DOWN）：仅处理 右 MID->UP 初始化，屏蔽执行区指令
        if (left == Switch::DOWN) {
            rotary_hold_ticks_ = 0;
            if (prev_right_ == Switch::MIDDLE && right == Switch::UP) {
                reset_auto_session();
                emit_command("dart-init");
            }
            return;
        }

        // 6. 执行层（左 MIDDLE）：同步带两段控制
        if (handle_belt_edges(right))
            return;

        handle_debug_triggers(left, right);
    }

    bool handle_belt_edges(rmcs_msgs::Switch right) {
        using rmcs_msgs::Switch;
        if (prev_right_ == Switch::MIDDLE && right == Switch::DOWN) {
            emit_command("dart-belt-down");
            return true;
        }
        if (prev_right_ == Switch::MIDDLE && right == Switch::UP) {
            emit_command("dart-belt-up");
            return true;
        }
        return false;
    }

    void handle_debug_triggers(rmcs_msgs::Switch left, rmcs_msgs::Switch right) {
        if (carriage_goto_pending_.exchange(false, std::memory_order_acquire)) {
            emit_carriage_goto(pending_carriage_goto_target_.load(std::memory_order_relaxed));
            return;
        }
        if (carriage_home_pending_.exchange(false, std::memory_order_relaxed)) {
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

    void reset_auto_session() {
        rotary_hold_ticks_ = 0;
        chassis_zero_calibrate_pending_.store(false, std::memory_order_relaxed);
        chassis_level_pending_.store(false, std::memory_order_relaxed);
        carriage_home_pending_.store(false, std::memory_order_relaxed);
        carriage_goto_pending_.store(false, std::memory_order_relaxed);
    }

    void emit_carriage_goto(int64_t target) {
        emit_command("dart-carriage-goto:" + std::to_string(target));
    }

    void emit_command(std::string_view cmd) {
        *command_output_ = std::string{cmd};
        RCLCPP_INFO(get_logger(), "[DartAgentRemoteBridge] -> \"%s\"", command_output_->c_str());
    }

    rmcs_msgs::Switch prev_left_{rmcs_msgs::Switch::UNKNOWN};
    rmcs_msgs::Switch prev_right_{rmcs_msgs::Switch::UNKNOWN};
    uint32_t rotary_hold_ticks_{0};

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
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr agent_command_subscription_;

    std::mutex pending_cmd_mutex_;
    std::string pending_external_cmd_;

    OutputInterface<std::string> command_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::DartAgentRemoteBridge, rmcs_executor::Component)
