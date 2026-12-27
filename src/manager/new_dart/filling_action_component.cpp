#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// FillingActionComponent
//   装填机构原子动作组件（两颗 LK MG4005 升降 + 挡镖 PWM 舵机）：
//     - UP_TO_LIMIT / DOWN_TO_LIMIT：定速到限位（起步宽限 + 速度/力矩堵转确认，任一堵转两侧同停）
//     - HOLD                        ：LK 速度 0 保持，挡镖舵机回挡镖位（安全防掉镖）
//     - SERVO_BLOCK / SERVO_RELEASE ：挡镖舵机写挡镖/放平目标（机械自分镖，不做精密下放时序）
//   经伴生 CommandComponent 输出给薄 FillingNewController，保证拓扑单向、按 seq 回执。
// ═════════════════════════════════════════════════════════════════════════════
class FillingActionComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using ActionCmd = rmcs_dart_guidance::msg::FillingActionCommand;
    using ActionType = rmcs_dart_guidance::msg::FillingActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;
    using MechStatus = rmcs_dart_guidance::msg::MechanismStatus;

public:
    FillingActionComponent()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(get_component_name() + "_command")) {
        register_input("/dart/filling_action/command", command_input_, false);
        register_input("/dart/filling_lift/left_motor/velocity", left_velocity_, false);
        register_input("/dart/filling_lift/right_motor/velocity", right_velocity_, false);
        register_input("/dart/filling_lift/left_motor/torque", left_torque_, false);
        register_input("/dart/filling_lift/right_motor/torque", right_torque_, false);

        command_component_->register_output(
            "/dart/filling_lift/left_motor/cmd_velocity", left_cmd_velocity_, 0.0);
        command_component_->register_output(
            "/dart/filling_lift/right_motor/cmd_velocity", right_cmd_velocity_, 0.0);
        command_component_->register_output(
            "/dart/filling_lift/cmd_torque_limit", cmd_torque_limit_, 1.2);
        command_component_->register_output(
            "/dart/filling_servo/cmd_value", servo_cmd_value_, 1.0);

        register_output("/dart/filling_action/feedback", feedback_output_, Feedback{});

        get_parameter_or("lk_up_speed", lk_up_speed_, 2.0);
        get_parameter_or("lk_down_speed", lk_down_speed_, 2.0);
        get_parameter_or("lk_direction_sign", lk_direction_sign_, 1.0);
        get_parameter_or("lk_torque_limit", lk_torque_limit_, 1.2);
        get_parameter_or("stall_velocity_threshold", stall_velocity_threshold_, 0.1);
        get_parameter_or("stall_torque_threshold", stall_torque_threshold_, 0.2);
        int64_t stall_confirm = 100;
        get_parameter_or("stall_confirm_ticks", stall_confirm, int64_t{100});
        stall_confirm_ticks_ = static_cast<uint64_t>(std::max<int64_t>(1, stall_confirm));
        int64_t stall_grace = 300;
        get_parameter_or("stall_grace_ticks", stall_grace, int64_t{300});
        stall_grace_ticks_ = static_cast<uint64_t>(std::max<int64_t>(0, stall_grace));
        int64_t servo_settle = 100;
        get_parameter_or("servo_settle_ticks", servo_settle, int64_t{100});
        servo_settle_ticks_ = static_cast<uint64_t>(std::max<int64_t>(0, servo_settle));

        lk_torque_limit_ = std::max(std::abs(lk_torque_limit_), 1e-3);
        *cmd_torque_limit_ = lk_torque_limit_;
    }

    FillingActionComponent(const FillingActionComponent&) = delete;
    FillingActionComponent& operator=(const FillingActionComponent&) = delete;
    FillingActionComponent(FillingActionComponent&&) = delete;
    FillingActionComponent& operator=(FillingActionComponent&&) = delete;

    ~FillingActionComponent() override = default;

    void before_updating() override {
        bind_or(command_input_, ActionCmd{}, "/dart/filling_action/command");
        bind_or(left_velocity_, 0.0, "/dart/filling_lift/left_motor/velocity");
        bind_or(right_velocity_, 0.0, "/dart/filling_lift/right_motor/velocity");
        bind_or(left_torque_, 0.0, "/dart/filling_lift/left_motor/torque");
        bind_or(right_torque_, 0.0, "/dart/filling_lift/right_motor/torque");
    }

    void update() override {
        const ActionCmd cmd = *command_input_;
        const bool is_new = (cmd.seq != active_seq_);
        if (is_new) {
            active_seq_ = cmd.seq;
            active_type_ = cmd.type;
            active_ticks_ = 0;
            stall_ticks_ = 0;
        } else if (status_ == MechStatus::BUSY) {
            ++active_ticks_;
        }

        if (is_new || status_ == MechStatus::BUSY) {
            status_ = dispatch_action(cmd, is_new);
        }

        *feedback_output_ = Feedback{active_seq_, status_};
    }

private:
    class CommandComponent : public rmcs_executor::Component {
    public:
        void update() override {}
    };

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    MechStatus dispatch_action(const ActionCmd& cmd, bool is_new) {
        switch (active_type_) {
        case ActionType::IDLE:
            drive_lk_stop();
            return MechStatus::IDLE;

        case ActionType::HOLD:
            drive_lk_stop();
            *servo_cmd_value_ = 1.0;
            return MechStatus::SUCCEEDED;

        case ActionType::UP_TO_LIMIT:
            return run_to_limit(lk_up_speed_, true, cmd.param, is_new);

        case ActionType::DOWN_TO_LIMIT:
            return run_to_limit(lk_down_speed_, false, cmd.param, is_new);

        case ActionType::SERVO_BLOCK:
            drive_lk_stop();
            *servo_cmd_value_ = 1.0;
            return active_ticks_ >= servo_settle_ticks_ ? MechStatus::SUCCEEDED
                                                       : MechStatus::BUSY;

        case ActionType::SERVO_RELEASE:
            drive_lk_stop();
            *servo_cmd_value_ = 0.0;
            return active_ticks_ >= servo_settle_ticks_ ? MechStatus::SUCCEEDED
                                                       : MechStatus::BUSY;
        }
        return MechStatus::IDLE;
    }

    MechStatus run_to_limit(double default_speed, bool upward, double override_speed, bool is_new) {
        if (is_new) {
            const double speed = (std::isfinite(override_speed) && override_speed > 0.0)
                                     ? override_speed
                                     : std::abs(default_speed);
            active_velocity_ = lk_direction_sign_ * (upward ? speed : -speed);
            stall_ticks_ = 0;
        }

        drive_lk_velocity(active_velocity_, lk_torque_limit_);

        if (active_ticks_ >= stall_grace_ticks_) {
            const double l_v = std::abs(*left_velocity_);
            const double r_v = std::abs(*right_velocity_);
            const double l_t = std::abs(*left_torque_);
            const double r_t = std::abs(*right_torque_);
            const bool l_stall =
                l_v < stall_velocity_threshold_ && l_t > stall_torque_threshold_;
            const bool r_stall =
                r_v < stall_velocity_threshold_ && r_t > stall_torque_threshold_;

            stall_ticks_ = (l_stall || r_stall) ? (stall_ticks_ + 1) : 0;
            if (stall_ticks_ >= stall_confirm_ticks_) {
                drive_lk_stop();
                RCLCPP_INFO(
                    get_logger(), "[FillingAction] %s reached limit (stall confirmed)",
                    upward ? "UP_TO_LIMIT" : "DOWN_TO_LIMIT");
                return MechStatus::SUCCEEDED;
            }
        }
        return MechStatus::BUSY;
    }

    void drive_lk_velocity(double velocity, double torque_limit) {
        *left_cmd_velocity_ = velocity;
        *right_cmd_velocity_ = velocity;
        *cmd_torque_limit_ = std::abs(torque_limit);
    }

    void drive_lk_stop() { drive_lk_velocity(0.0, lk_torque_limit_); }

    double lk_up_speed_{2.0};
    double lk_down_speed_{2.0};
    double lk_direction_sign_{1.0};
    double lk_torque_limit_{1.2};
    double stall_velocity_threshold_{0.1};
    double stall_torque_threshold_{0.2};
    uint64_t stall_confirm_ticks_{100};
    uint64_t stall_grace_ticks_{300};
    uint64_t servo_settle_ticks_{100};

    std::shared_ptr<CommandComponent> command_component_;

    uint32_t active_seq_{0};
    ActionType active_type_{ActionType::IDLE};
    uint64_t active_ticks_{0};
    uint64_t stall_ticks_{0};
    double active_velocity_{0.0};
    MechStatus status_{MechStatus::IDLE};

    InputInterface<ActionCmd> command_input_;
    InputInterface<double> left_velocity_;
    InputInterface<double> right_velocity_;
    InputInterface<double> left_torque_;
    InputInterface<double> right_torque_;

    OutputInterface<double> left_cmd_velocity_;
    OutputInterface<double> right_cmd_velocity_;
    OutputInterface<double> cmd_torque_limit_;
    OutputInterface<double> servo_cmd_value_;
    OutputInterface<Feedback> feedback_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::FillingActionComponent, rmcs_executor::Component)
