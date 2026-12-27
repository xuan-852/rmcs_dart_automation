#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// CarriageActionComponent
//   弹舱原子动作组件：接收 DartAgent 的 (seq, ActionType) 指令，执行：
//     - HOLD      : 零速停车保持
//     - HOME      : 单次微动开关归零（可配 back_off_distance=0 直接停在触发位）
//     - CALIBRATE : 锁存软件零点（优先取 HOME 触发瞬间编码器值）
//     - GOTO      : 下发相对零点的目标编码器位置，由下层跑位置闭环
// ═════════════════════════════════════════════════════════════════════════════
class CarriageActionComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using ActionCmd = rmcs_dart_guidance::msg::CarriageActionCommand;
    using ActionType = rmcs_dart_guidance::msg::CarriageActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;
    using MechStatus = rmcs_dart_guidance::msg::MechanismStatus;

public:
    CarriageActionComponent()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/dart/carriage_action/command", command_input_, false);
        register_input("/dart/carriage_motor/encoder_angle", encoder_angle_, false);
        register_input("/dart/micro_switch", micro_switch_, false);
        register_input("/dart/micro_switch/valid", micro_switch_valid_, false);

        register_output("/dart/carriage_motor/cmd_velocity", cmd_velocity_, 0.0);
        register_output("/dart/carriage_motor/cmd_target_encoder", cmd_target_encoder_, int64_t{0});
        register_output("/dart/carriage_action/feedback", feedback_output_, Feedback{});

        load_parameters();
    }

    CarriageActionComponent(const CarriageActionComponent&) = delete;
    CarriageActionComponent& operator=(const CarriageActionComponent&) = delete;
    CarriageActionComponent(CarriageActionComponent&&) = delete;
    CarriageActionComponent& operator=(CarriageActionComponent&&) = delete;

    ~CarriageActionComponent() override = default;

    void before_updating() override {
        bind_or(command_input_, ActionCmd{}, "/dart/carriage_action/command");
        bind_or(encoder_angle_, int64_t{0}, "/dart/carriage_motor/encoder_angle");
        bind_or(micro_switch_, false, "/dart/micro_switch");
        if (!micro_switch_valid_.ready())
            micro_switch_valid_.make_and_bind_directly(true);
    }

    void update() override {
        const ActionCmd cmd = *command_input_;
        if (cmd.seq != active_seq_) {
            active_seq_ = cmd.seq;
            active_type_ = cmd.type;
            active_ticks_ = 0;
            status_ = start_action(cmd);
        } else if (status_ == MechStatus::BUSY) {
            ++active_ticks_;
            status_ = tick_action();
        }
        *feedback_output_ = Feedback{active_seq_, status_};
    }

private:
    enum class HomePhase { kClearSwitch, kSeekSwitch, kBackOff };

    static constexpr uint32_t kSwitchConfirmTicks = 30;
    static constexpr uint32_t kSwitchReleaseTicks = 10;
    static constexpr uint64_t kCalibrateHoldTicks = 5;

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    void load_parameters() {
        get_parameter_or("carriage_home_velocity", home_velocity_, 2.0);
        get_parameter_or("carriage_back_off_velocity", back_off_velocity_, -1.5);
        get_parameter_or("carriage_back_off_distance", back_off_distance_, int64_t{3000});

        int64_t tolerance = 100;
        get_parameter_or("carriage_position_tolerance", tolerance, int64_t{100});
        position_tolerance_ = std::abs(tolerance);

        int64_t settle_ticks = 500;
        get_parameter_or("carriage_position_settle_ticks", settle_ticks, int64_t{500});
        position_settle_ticks_ = static_cast<int>(std::max<int64_t>(settle_ticks, 1));
    }

    MechStatus start_action(const ActionCmd& cmd) {
        switch (active_type_) {
        case ActionType::IDLE:
            return MechStatus::IDLE;
        case ActionType::HOLD:
            drive_hold();
            return MechStatus::SUCCEEDED;
        case ActionType::HOME:
            return start_home();
        case ActionType::GOTO:
            return start_goto(cmd.target_encoder);
        case ActionType::CALIBRATE:
            return start_calibrate();
        }
        return MechStatus::IDLE;
    }

    MechStatus tick_action() {
        switch (active_type_) {
        case ActionType::HOME:
            return run_home();
        case ActionType::GOTO:
            return run_goto();
        case ActionType::CALIBRATE:
            drive_hold();
            return active_ticks_ >= kCalibrateHoldTicks ? MechStatus::SUCCEEDED : MechStatus::BUSY;
        default:
            return status_;
        }
    }

    // ── HOME：若起点压着开关先退开释放 → 低速寻开关消抖锁存 → 按需退离 ──────
    MechStatus start_home() {
        if (!*micro_switch_valid_) {
            drive_hold();
            RCLCPP_ERROR(get_logger(), "[CarriageAction] HOME rejected: micro switch feedback invalid");
            return MechStatus::FAILED;
        }
        home_switch_ticks_ = 0;
        home_hit_encoder_ = 0;
        home_hit_valid_ = false;
        if (*micro_switch_) {
            home_phase_ = HomePhase::kClearSwitch;
            RCLCPP_WARN(
                get_logger(),
                "[CarriageAction] switch already active at HOME start (encoder=%ld), clearing first",
                static_cast<long>(*encoder_angle_));
        } else {
            home_phase_ = HomePhase::kSeekSwitch;
        }
        return run_home();
    }

    MechStatus run_home() {
        if (!*micro_switch_valid_) {
            drive_hold();
            RCLCPP_ERROR(get_logger(), "[CarriageAction] HOME aborted: micro switch feedback expired");
            return MechStatus::FAILED;
        }
        if (home_phase_ == HomePhase::kClearSwitch) {
            drive_velocity(back_off_velocity_);
            home_switch_ticks_ = *micro_switch_ ? 0 : (home_switch_ticks_ + 1);
            if (home_switch_ticks_ >= kSwitchReleaseTicks) {
                home_phase_ = HomePhase::kSeekSwitch;
                home_switch_ticks_ = 0;
            }
            return MechStatus::BUSY;
        }

        if (home_phase_ == HomePhase::kSeekSwitch) {
            drive_velocity(home_velocity_);
            if (!*micro_switch_) {
                if (home_switch_ticks_ > 0) {
                    RCLCPP_WARN(
                        get_logger(),
                        "[CarriageAction] switch glitch ignored (%u ticks at encoder=%ld)",
                        home_switch_ticks_, static_cast<long>(*encoder_angle_));
                    home_switch_ticks_ = 0;
                }
                return MechStatus::BUSY;
            }
            if (++home_switch_ticks_ < kSwitchConfirmTicks)
                return MechStatus::BUSY;

            home_hit_encoder_ = *encoder_angle_;
            home_hit_valid_ = true;
            RCLCPP_INFO(
                get_logger(), "[CarriageAction] switch hit at encoder=%ld, %s",
                static_cast<long>(home_hit_encoder_),
                back_off_distance_ <= 0 ? "holding at trigger" : "backing off");

            if (back_off_distance_ <= 0) {
                drive_hold();
                return MechStatus::SUCCEEDED;
            }
            home_phase_ = HomePhase::kBackOff;
            drive_velocity(back_off_velocity_);
            return MechStatus::BUSY;
        }

        drive_velocity(back_off_velocity_);
        const int64_t current = *encoder_angle_;
        const int64_t moved = std::abs(current - home_hit_encoder_);
        if (moved < back_off_distance_)
            return MechStatus::BUSY;

        drive_hold();
        if (*micro_switch_) {
            RCLCPP_WARN(
                get_logger(),
                "[CarriageAction] backed off %ld counts but switch still active",
                static_cast<long>(moved));
        }
        RCLCPP_INFO(
            get_logger(), "[CarriageAction] backed off %ld counts (encoder=%ld), done",
            static_cast<long>(moved), static_cast<long>(current));
        return MechStatus::SUCCEEDED;
    }

    // ── GOTO / CALIBRATE ────────────────────────────────────────────────────
    MechStatus start_goto(int64_t target_rel) {
        if (!calibrated_) {
            drive_hold();
            RCLCPP_ERROR(get_logger(), "[CarriageAction] GOTO rejected: not calibrated");
            return MechStatus::FAILED;
        }
        goto_target_rel_ = target_rel;
        goto_settle_count_ = 0;
        return run_goto();
    }

    MechStatus run_goto() {
        const int64_t target_encoder = calib_zero_offset_ + goto_target_rel_;
        drive_position(target_encoder);

        const int64_t actual = *encoder_angle_;
        const int64_t diff = actual - target_encoder;
        if (std::abs(diff) <= position_tolerance_) {
            if (++goto_settle_count_ >= position_settle_ticks_) {
                drive_hold();
                RCLCPP_INFO(
                    get_logger(),
                    "[CarriageAction] GOTO settled: rel=%ld target=%ld actual=%ld diff=%ld",
                    static_cast<long>(goto_target_rel_), static_cast<long>(target_encoder),
                    static_cast<long>(actual), static_cast<long>(diff));
                return MechStatus::SUCCEEDED;
            }
        } else {
            goto_settle_count_ = 0;
        }
        return MechStatus::BUSY;
    }

    MechStatus start_calibrate() {
        calib_zero_offset_ = home_hit_valid_ ? home_hit_encoder_ : *encoder_angle_;
        calibrated_ = true;
        RCLCPP_INFO(
            get_logger(), "[CarriageAction] calibrated zero=%ld (current=%ld, from_home=%s)",
            static_cast<long>(calib_zero_offset_), static_cast<long>(*encoder_angle_),
            home_hit_valid_ ? "true" : "false");
        drive_hold();
        return MechStatus::BUSY;
    }

    void drive_velocity(double velocity) { *cmd_velocity_ = velocity; }
    void drive_hold() { drive_velocity(0.0); }
    void drive_position(int64_t target_encoder) {
        *cmd_target_encoder_ = target_encoder;
        *cmd_velocity_ = std::numeric_limits<double>::quiet_NaN();
    }

    double home_velocity_{2.0};
    double back_off_velocity_{-1.5};
    int64_t back_off_distance_{3000};
    int64_t position_tolerance_{100};
    int position_settle_ticks_{500};

    uint32_t active_seq_{0};
    ActionType active_type_{ActionType::IDLE};
    uint64_t active_ticks_{0};
    MechStatus status_{MechStatus::IDLE};

    HomePhase home_phase_{HomePhase::kSeekSwitch};
    uint32_t home_switch_ticks_{0};
    int64_t home_hit_encoder_{0};
    bool home_hit_valid_{false};

    int64_t goto_target_rel_{0};
    int goto_settle_count_{0};
    int64_t calib_zero_offset_{0};
    bool calibrated_{false};

    InputInterface<ActionCmd> command_input_;
    InputInterface<int64_t> encoder_angle_;
    InputInterface<bool> micro_switch_;
    InputInterface<bool> micro_switch_valid_;

    OutputInterface<double> cmd_velocity_;
    OutputInterface<int64_t> cmd_target_encoder_;
    OutputInterface<Feedback> feedback_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::CarriageActionComponent, rmcs_executor::Component)
