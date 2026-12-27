#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// FillingActionComponent（装填原子动作执行组件：每个动作只写自己的设备端口）
//
//   输入接口：
//     /dart/filling_action/command              FillingActionCommand  订单号 seq + 动作类型
//     /dart/filling_lift/{left,right}_motor/{velocity,torque}  double  LK 速度/力矩反馈
//
//   输出接口（经伴生 CommandComponent 发出，避免拓扑成环）：
//     /dart/filling_lift/cmd_velocity           double  LK 目标速度（NaN 表示零电流）
//     /dart/filling_servo/cmd_value             double  挡镖舵机目标 [0,1]（1=挡镖，0=放平）
//     /dart/filling_action/feedback             ActionFeedback        回执 ack_seq + status
//
//   各动作写的端口一览（未列出的端口保持不变）：
//     IDLE            : 不写任何端口（上电初值 LK=NaN、舵机=1.0 挡镖）
//     HOLD            : 只写 LK cmd_velocity=0（停车）
//     SAFE_HOLD       : 写 LK cmd_velocity=0 且 舵机 cmd_value=1.0（故障安全态，仅 safe_stop 用）
//     UP_TO_LIMIT     : 只写 LK 定速上行，到限位后写 LK=0
//     DOWN_TO_LIMIT   : 只写 LK 定速下行，到限位后写 LK=0（要挡镖需在任务里显式先写 SERVO_BLOCK）
//     SERVO_BLOCK     : 只写挡镖舵机 cmd_value=1.0，等 servo_settle_ticks 后成功
//     SERVO_RELEASE   : 只写挡镖舵机 cmd_value=0.0，等 servo_settle_ticks 后成功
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
            "/dart/filling_lift/cmd_velocity", cmd_lk_velocity_, kNan);
        command_component_->register_output(
            "/dart/filling_servo/cmd_value", cmd_servo_value_, 1.0);

        register_output("/dart/filling_action/feedback", feedback_output_, Feedback{});

        load_parameters();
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

        if (is_new || status_ == MechStatus::BUSY)
            status_ = dispatch_action(cmd, is_new);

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
            return MechStatus::IDLE;

        case ActionType::HOLD:
            *cmd_lk_velocity_ = 0.0;
            return MechStatus::SUCCEEDED;

        case ActionType::SAFE_HOLD:
            *cmd_lk_velocity_ = 0.0;
            *cmd_servo_value_ = 1.0;
            return MechStatus::SUCCEEDED;

        case ActionType::UP_TO_LIMIT:
            return run_to_limit(true, is_new);

        case ActionType::DOWN_TO_LIMIT:
            return run_to_limit(false, is_new);

        case ActionType::SERVO_BLOCK:
            *cmd_servo_value_ = 1.0;
            return active_ticks_ >= servo_settle_ticks_ ? MechStatus::SUCCEEDED
                                                       : MechStatus::BUSY;

        case ActionType::SERVO_RELEASE:
            *cmd_servo_value_ = 0.0;
            return active_ticks_ >= servo_settle_ticks_ ? MechStatus::SUCCEEDED
                                                       : MechStatus::BUSY;
        }
        return MechStatus::IDLE;
    }

    MechStatus run_to_limit(bool upward, bool is_new) {
        if (is_new) {
            const double speed = std::abs(upward ? lk_up_speed_ : lk_down_speed_);
            active_velocity_ = lk_direction_sign_ * (upward ? speed : -speed);
            stall_ticks_ = 0;
        }

        *cmd_lk_velocity_ = active_velocity_;

        if (active_ticks_ < stall_grace_ticks_)
            return MechStatus::BUSY;

        const double left_vel = std::abs(*left_velocity_);
        const double right_vel = std::abs(*right_velocity_);
        const double left_tq = std::abs(*left_torque_);
        const double right_tq = std::abs(*right_torque_);
        const bool left_stall =
            left_vel < stall_velocity_threshold_ && left_tq > stall_torque_threshold_;
        const bool right_stall =
            right_vel < stall_velocity_threshold_ && right_tq > stall_torque_threshold_;

        // 任一电机先堵转即两侧一起停，避免平台被单侧拉着歪斜
        stall_ticks_ = (left_stall || right_stall) ? (stall_ticks_ + 1) : 0;
        if (stall_ticks_ < stall_confirm_ticks_)
            return MechStatus::BUSY;

        *cmd_lk_velocity_ = 0.0;
        RCLCPP_INFO(
            get_logger(), "[FillingAction] %s reached limit",
            upward ? "UP_TO_LIMIT" : "DOWN_TO_LIMIT");
        return MechStatus::SUCCEEDED;
    }

    void load_parameters() {
        get_parameter_or("lk_up_speed", lk_up_speed_, 2.0);
        get_parameter_or("lk_down_speed", lk_down_speed_, 2.0);
        get_parameter_or("lk_direction_sign", lk_direction_sign_, 1.0);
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
    }

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    double lk_up_speed_{2.0};
    double lk_down_speed_{2.0};
    double lk_direction_sign_{1.0};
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
    InputInterface<double> left_velocity_, right_velocity_, left_torque_, right_torque_;

    OutputInterface<double> cmd_lk_velocity_, cmd_servo_value_;
    OutputInterface<Feedback> feedback_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::FillingActionComponent, rmcs_executor::Component)
