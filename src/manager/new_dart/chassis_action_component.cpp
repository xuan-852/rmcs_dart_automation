#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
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
// ChassisActionComponent
//   新镖架 4z 底座调平上层动作组件：
//     接收 DartAgent 下发的 (seq, ChassisActionType) 指令，执行：
//       - ZERO_CALIBRATE：四腿找底部微动开关 → 锁存虚拟零点 → 同步回退；
//       - LEVEL：四轴 IMU 粗调平 → 参考腿下行触底 → 固定参考腿三轴精调平；
//     通过伴生 CommandComponent 输出 /dart/chassis/<axis>_motor/cmd_velocity 与
//     cmd_torque_limit 给底层 ChassisNewController。
// ═════════════════════════════════════════════════════════════════════════════
class ChassisActionComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using ActionCmd = rmcs_dart_guidance::msg::ChassisActionCommand;
    using ActionType = rmcs_dart_guidance::msg::ChassisActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;
    using MechStatus = rmcs_dart_guidance::msg::MechanismStatus;

public:
    ChassisActionComponent()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , command_component_(
              create_partner_component<CommandComponent>(get_component_name() + "_command")) {
        register_input("/dart/chassis_action/command", command_input_, false);

        for (std::size_t i = 0; i < kAxisCount; ++i) {
            const std::string prefix{kMotorPrefixes[i]};
            register_input(prefix + "/angle", angles_[i], false);
            register_input(prefix + "/bottom_limit_switch", bottom_limits_[i], false);

            command_component_->register_output(prefix + "/cmd_velocity", cmd_velocities_[i], kNan);
            command_component_->register_output(
                prefix + "/cmd_torque_limit", cmd_torque_limits_[i], kNan);
        }

        register_input("/dart/chassis/imu/pitch", pitch_, false);
        register_input("/dart/chassis/imu/roll", roll_, false);
        register_input("/dart/chassis/imu/pitch_rate", pitch_rate_, false);
        register_input("/dart/chassis/imu/roll_rate", roll_rate_, false);

        register_output("/dart/chassis_action/feedback", feedback_output_, Feedback{});

        load_parameters();
    }

    ChassisActionComponent(const ChassisActionComponent&) = delete;
    ChassisActionComponent& operator=(const ChassisActionComponent&) = delete;
    ChassisActionComponent(ChassisActionComponent&&) = delete;
    ChassisActionComponent& operator=(ChassisActionComponent&&) = delete;

    ~ChassisActionComponent() override = default;

    void before_updating() override {
        bind_or(command_input_, ActionCmd{}, "/dart/chassis_action/command");
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            const std::string prefix{kMotorPrefixes[i]};
            bind_or(angles_[i], kNan, (prefix + "/angle").c_str());
            bind_or(bottom_limits_[i], false, (prefix + "/bottom_limit_switch").c_str());
        }
        bind_or(pitch_, kNan, "/dart/chassis/imu/pitch");
        bind_or(roll_, kNan, "/dart/chassis/imu/roll");
        bind_or(pitch_rate_, 0.0, "/dart/chassis/imu/pitch_rate");
        bind_or(roll_rate_, 0.0, "/dart/chassis/imu/roll_rate");
    }

    void update() override {
        const ActionCmd cmd = *command_input_;
        const bool is_new = (cmd.seq != active_seq_);
        if (is_new) {
            active_seq_ = cmd.seq;
            active_type_ = cmd.type;
            reset_action_state();
        } else if (status_ == MechStatus::BUSY) {
            ++active_ticks_;
        }

        if (is_new || status_ == MechStatus::BUSY) {
            status_ = dispatch_action(is_new);
        }

        *feedback_output_ = Feedback{active_seq_, status_};
    }

private:
    static constexpr std::size_t kAxisCount = 4;
    static constexpr std::size_t kFrontLeft = 0;
    static constexpr std::size_t kNoAxis = kAxisCount;
    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    static constexpr int kLogThrottleMs = 1000;

    static constexpr std::array<const char*, kAxisCount> kAxisNames{
        "front_left",
        "front_right",
        "back_left",
        "back_right",
    };

    static constexpr std::array<const char*, kAxisCount> kMotorPrefixes{
        "/dart/chassis/front_left_motor",
        "/dart/chassis/front_right_motor",
        "/dart/chassis/back_left_motor",
        "/dart/chassis/back_right_motor",
    };

    static constexpr std::array<double, kAxisCount> kPitchSign{1.0, 1.0, -1.0, -1.0};
    static constexpr std::array<double, kAxisCount> kRollSign{1.0, -1.0, 1.0, -1.0};

    enum class Stage {
        NONE,
        ZERO_FIND_BOTTOM,
        ZERO_ROLLBACK,
        ZERO_FINAL_HOLD,
        LEVEL_ADJUST,
        LEVEL_DESCEND,
        LEVEL_REFERENCE_DESCEND,
        LEVEL_THREE_AXIS,
    };

    struct LevelPid {
        double kp{0.5};
        double ki{0.0};
        double kd{0.0};
        double integral_min{-std::numeric_limits<double>::infinity()};
        double integral_max{std::numeric_limits<double>::infinity()};
        double output_min{-std::numeric_limits<double>::infinity()};
        double output_max{std::numeric_limits<double>::infinity()};

        void reset() {
            last_err = kNan;
            integral = 0.0;
        }

        double update(double err) {
            if (!std::isfinite(err))
                return kNan;
            double out = kp * err + ki * integral;
            integral = std::clamp(integral + err, integral_min, integral_max);
            if (std::isfinite(last_err))
                out += kd * (err - last_err);
            last_err = err;
            return std::clamp(out, output_min, output_max);
        }

        double last_err{kNan};
        double integral{0.0};
    };

    struct AxisSnapshot {
        std::array<double, kAxisCount> angle{};
        std::array<bool, kAxisCount> bottom_limit{};
        double pitch{kNan};
        double roll{kNan};
        double pitch_rate{0.0};
        double roll_rate{0.0};
        bool has_axis_feedback{false};
        bool has_attitude{false};
    };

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

    void load_parameters() {
        zero_down_speed_ = std::abs(get_parameter_or("zero_down_speed", 2.0));
        zero_rollback_speed_ = std::abs(get_parameter_or("zero_rollback_speed", 2.0));
        zero_rollback_angle_ = std::abs(get_parameter_or("zero_rollback_angle", 12.566));
        level_descend_speed_ = std::abs(get_parameter_or("level_descend_speed", 0.5));
        upper_soft_limit_angle_ = std::abs(get_parameter_or("upper_soft_limit_angle", 250.0));
        chassis_velocity_limit_ = std::abs(get_parameter_or("chassis_velocity_limit", 3.0));
        chassis_torque_limit_ = std::abs(get_parameter_or("chassis_torque_limit", 1.0));

        int64_t zero_hold_ticks = 500;
        get_parameter_or("zero_hold_ticks", zero_hold_ticks, int64_t{500});
        zero_hold_ticks_ = std::max<int64_t>(zero_hold_ticks, 0);

        int64_t level_settle_ticks = 200;
        get_parameter_or("level_settle_ticks", level_settle_ticks, int64_t{200});
        level_settle_ticks_ = std::max<int64_t>(level_settle_ticks, 1);

        level_pitch_tolerance_ = std::abs(get_parameter_or("level_pitch_tolerance", 0.01));
        level_roll_tolerance_ = std::abs(get_parameter_or("level_roll_tolerance", 0.01));
        level_pitch_offset_ = get_parameter_or("pitch_offset", 0.0);
        level_roll_offset_ = get_parameter_or("roll_offset", 0.0);
        level_correction_velocity_deadband_ =
            std::abs(get_parameter_or("level_correction_velocity_deadband", 0.02));
        level_pitch_rate_kd_ = get_parameter_or("level_pitch_rate_kd", 0.0);
        level_roll_rate_kd_ = get_parameter_or("level_roll_rate_kd", 0.0);

        load_pid_parameters("level_pitch_pid_", level_pitch_pid_, 0.5, 0.0, 0.0);
        load_pid_parameters("level_roll_pid_", level_roll_pid_, 0.5, 0.0, 0.0);
    }

    void load_pid_parameters(
        const std::string& prefix, LevelPid& pid, double kp_def, double ki_def, double kd_def) {
        pid.kp = get_parameter_or(prefix + "kp", kp_def);
        pid.ki = get_parameter_or(prefix + "ki", ki_def);
        pid.kd = get_parameter_or(prefix + "kd", kd_def);
        pid.integral_min = get_parameter_or(prefix + "integral_min", pid.integral_min);
        pid.integral_max = get_parameter_or(prefix + "integral_max", pid.integral_max);
        pid.output_min = get_parameter_or(prefix + "output_min", pid.output_min);
        pid.output_max = get_parameter_or(prefix + "output_max", pid.output_max);
        pid.reset();
    }

    void reset_action_state() {
        active_ticks_ = 0;
        stage_ = Stage::NONE;
        pending_zero_angle_.fill(kNan);
        zero_latched_.fill(false);
        axis_hold_ticks_.fill(0);
        rollback_done_.fill(false);
        final_hold_ticks_ = 0;
        reference_axis_ = kNoAxis;
        settle_ticks_ = 0;
        level_pitch_pid_.reset();
        level_roll_pid_.reset();
    }

    MechStatus dispatch_action(bool is_new) {
        if (active_type_ == ActionType::IDLE) {
            publish_raw_nan();
            return MechStatus::IDLE;
        }
        if (active_type_ == ActionType::HOLD) {
            std::array<double, kAxisCount> zero_vel{};
            zero_vel.fill(0.0);
            publish_raw_velocities(zero_vel);
            return MechStatus::SUCCEEDED;
        }

        if (is_new) {
            if (active_type_ == ActionType::ZERO_CALIBRATE) {
                stage_ = Stage::ZERO_FIND_BOTTOM;
            } else if (active_type_ == ActionType::LEVEL) {
                stage_ = Stage::LEVEL_ADJUST;
                RCLCPP_INFO(get_logger(), "[ChassisAction] LEVEL phase 1 start: adjust");
            }
        }

        AxisSnapshot snapshot{};
        std::array<double, kAxisCount> target_velocities{};
        target_velocities.fill(kNan);

        const MechStatus next =
            (active_type_ == ActionType::ZERO_CALIBRATE)
                ? update_zero_calibrate(snapshot, target_velocities)
                : update_level(snapshot, target_velocities);

        if (next == MechStatus::SUCCEEDED || next == MechStatus::FAILED) {
            publish_raw_nan();
        } else {
            publish_protected(target_velocities, snapshot);
        }
        return next;
    }

    bool read_axis_feedback(AxisSnapshot& snapshot) const {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (!angles_[i].ready() || !std::isfinite(*angles_[i]) || !bottom_limits_[i].ready()) {
                snapshot.has_axis_feedback = false;
                return false;
            }
            snapshot.angle[i] = *angles_[i];
            snapshot.bottom_limit[i] = *bottom_limits_[i];
        }
        snapshot.has_axis_feedback = true;
        return true;
    }

    bool read_attitude(AxisSnapshot& snapshot) const {
        if (!pitch_.ready() || !std::isfinite(*pitch_) || !roll_.ready()
            || !std::isfinite(*roll_)) {
            snapshot.has_attitude = false;
            return false;
        }
        snapshot.pitch = *pitch_;
        snapshot.roll = *roll_;
        snapshot.pitch_rate =
            pitch_rate_.ready() && std::isfinite(*pitch_rate_) ? *pitch_rate_ : 0.0;
        snapshot.roll_rate = roll_rate_.ready() && std::isfinite(*roll_rate_) ? *roll_rate_ : 0.0;
        snapshot.has_attitude = true;
        return true;
    }

    MechStatus fail(const char* message) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "%s", message);
        return MechStatus::FAILED;
    }

    MechStatus update_zero_calibrate(
        AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        if (!read_axis_feedback(snapshot))
            return fail("[ChassisAction] ZERO_CALIBRATE missing axis feedback");

        switch (stage_) {
        case Stage::ZERO_FIND_BOTTOM:
            for (std::size_t i = 0; i < kAxisCount; ++i) {
                if (!zero_latched_[i] && snapshot.bottom_limit[i]) {
                    zero_latched_[i] = true;
                    pending_zero_angle_[i] = snapshot.angle[i];
                    axis_hold_ticks_[i] = 0;
                    RCLCPP_INFO(
                        get_logger(), "[ChassisAction] %s hit bottom at %.3f", kAxisNames[i],
                        pending_zero_angle_[i]);
                }
                if (!zero_latched_[i]) {
                    target_velocities[i] = -zero_down_speed_;
                } else if (axis_hold_ticks_[i] < zero_hold_ticks_) {
                    target_velocities[i] = 0.0;
                    ++axis_hold_ticks_[i];
                } else {
                    target_velocities[i] = kNan;
                }
            }
            if (all_zero_axes_ready_to_commit()) {
                zero_angle_ = pending_zero_angle_;
                zero_valid_ = true;
                rollback_done_.fill(false);
                stage_ = Stage::ZERO_ROLLBACK;
                RCLCPP_INFO(get_logger(), "[ChassisAction] all 4 axes zeroed, rolling back");
            }
            return MechStatus::BUSY;

        case Stage::ZERO_ROLLBACK:
            for (std::size_t i = 0; i < kAxisCount; ++i) {
                if (rollback_done_[i]) {
                    target_velocities[i] = 0.0;
                    continue;
                }
                if (snapshot.angle[i] - zero_angle_[i] >= zero_rollback_angle_) {
                    rollback_done_[i] = true;
                    target_velocities[i] = 0.0;
                } else {
                    target_velocities[i] = zero_rollback_speed_;
                }
            }
            if (std::all_of(rollback_done_.begin(), rollback_done_.end(), [](bool v) { return v; })) {
                final_hold_ticks_ = 0;
                stage_ = Stage::ZERO_FINAL_HOLD;
            }
            return MechStatus::BUSY;

        case Stage::ZERO_FINAL_HOLD:
            if (final_hold_ticks_ < zero_hold_ticks_) {
                target_velocities.fill(0.0);
                ++final_hold_ticks_;
                return MechStatus::BUSY;
            }
            return MechStatus::SUCCEEDED;

        default: return fail("[ChassisAction] ZERO_CALIBRATE invalid stage");
        }
    }

    bool all_zero_axes_ready_to_commit() const {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (!zero_latched_[i] || axis_hold_ticks_[i] < zero_hold_ticks_
                || !std::isfinite(pending_zero_angle_[i])) {
                return false;
            }
        }
        return true;
    }

    MechStatus
        update_level(AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        if (!zero_valid_)
            return fail("[ChassisAction] LEVEL ignored because zero is invalid (calibrate first)");
        if (!read_axis_feedback(snapshot))
            return fail("[ChassisAction] LEVEL missing axis feedback");
        if (!read_attitude(snapshot))
            return fail("[ChassisAction] LEVEL missing IMU attitude");

        switch (stage_) {
        case Stage::LEVEL_ADJUST: return update_level_adjust(snapshot, target_velocities);
        case Stage::LEVEL_DESCEND: return update_level_descend(snapshot, target_velocities);
        case Stage::LEVEL_REFERENCE_DESCEND:
            return update_level_reference_descend(snapshot, target_velocities);
        case Stage::LEVEL_THREE_AXIS: return update_level_three_axis(snapshot, target_velocities);
        default: return fail("[ChassisAction] LEVEL invalid stage");
        }
    }

    MechStatus update_level_adjust(
        const AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        std::array<bool, kAxisCount> allowed{true, true, true, true};
        const auto correction = level_correction(snapshot, allowed);
        if (!correction.valid)
            return fail("[ChassisAction] LEVEL four-axis correction failed");

        target_velocities = correction.velocity;
        settle_ticks_ = level_stable(snapshot, correction.velocity, allowed) ? (settle_ticks_ + 1) : 0;

        if (settle_ticks_ >= level_settle_ticks_) {
            reference_axis_ = select_reference_axis(snapshot);
            RCLCPP_INFO(
                get_logger(),
                "[ChassisAction] LEVEL phase 1 end: pitch=%.5f roll=%.5f ref=%s -> descend",
                snapshot.pitch, snapshot.roll, kAxisNames[reference_axis_]);
            settle_ticks_ = 0;
            stage_ = Stage::LEVEL_DESCEND;
        }
        return MechStatus::BUSY;
    }

    MechStatus update_level_descend(
        const AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        if (reference_axis_ == kNoAxis)
            return fail("[ChassisAction] LEVEL reference axis missing");

        if (snapshot.bottom_limit[reference_axis_]) {
            RCLCPP_INFO(
                get_logger(), "[ChassisAction] LEVEL phase 2 end: %s reached bottom -> three-axis",
                kAxisNames[reference_axis_]);
            stage_ = Stage::LEVEL_THREE_AXIS;
            target_velocities.fill(kNan);
            target_velocities[reference_axis_] = 0.0;
            return MechStatus::BUSY;
        }

        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (i != reference_axis_ && snapshot.bottom_limit[i]) {
                RCLCPP_INFO(
                    get_logger(), "[ChassisAction] %s hit bottom before %s -> ref descend",
                    kAxisNames[i], kAxisNames[reference_axis_]);
                stage_ = Stage::LEVEL_REFERENCE_DESCEND;
                target_velocities.fill(kNan);
                target_velocities[reference_axis_] = -level_descend_speed_;
                return MechStatus::BUSY;
            }
        }

        std::array<bool, kAxisCount> allowed{true, true, true, true};
        const auto correction = level_correction(snapshot, allowed);
        if (!correction.valid)
            return fail("[ChassisAction] LEVEL descend correction failed");

        for (std::size_t i = 0; i < kAxisCount; ++i)
            target_velocities[i] = correction.velocity[i] - level_descend_speed_;
        return MechStatus::BUSY;
    }

    MechStatus update_level_reference_descend(
        const AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        if (reference_axis_ == kNoAxis)
            return fail("[ChassisAction] LEVEL reference axis missing");
        if (snapshot.bottom_limit[reference_axis_]) {
            RCLCPP_INFO(
                get_logger(), "[ChassisAction] LEVEL ref=%s reached bottom -> three-axis",
                kAxisNames[reference_axis_]);
            stage_ = Stage::LEVEL_THREE_AXIS;
            target_velocities.fill(kNan);
            target_velocities[reference_axis_] = 0.0;
            return MechStatus::BUSY;
        }
        target_velocities.fill(kNan);
        target_velocities[reference_axis_] = -level_descend_speed_;
        return MechStatus::BUSY;
    }

    MechStatus update_level_three_axis(
        const AxisSnapshot& snapshot, std::array<double, kAxisCount>& target_velocities) {
        if (reference_axis_ == kNoAxis)
            return fail("[ChassisAction] LEVEL reference axis missing");

        std::array<bool, kAxisCount> allowed{true, true, true, true};
        allowed[reference_axis_] = false;

        const auto correction = level_correction(snapshot, allowed);
        if (!correction.valid)
            return fail("[ChassisAction] LEVEL three-axis correction failed");

        target_velocities = correction.velocity;
        target_velocities[reference_axis_] = 0.0;

        settle_ticks_ = level_stable(snapshot, correction.velocity, allowed) ? (settle_ticks_ + 1) : 0;
        if (settle_ticks_ >= level_settle_ticks_) {
            RCLCPP_INFO(
                get_logger(), "[ChassisAction] LEVEL done: pitch=%.5f roll=%.5f", snapshot.pitch,
                snapshot.roll);
            return MechStatus::SUCCEEDED;
        }
        return MechStatus::BUSY;
    }

    struct CorrectionResult {
        std::array<double, kAxisCount> velocity{kNan, kNan, kNan, kNan};
        bool valid{false};
    };

    CorrectionResult level_correction(
        const AxisSnapshot& snapshot, const std::array<bool, kAxisCount>& allowed) {
        const double pitch_err = level_pitch_offset_ - snapshot.pitch;
        const double roll_err = level_roll_offset_ - snapshot.roll;
        const double pitch_cmd =
            level_pitch_pid_.update(pitch_err) - level_pitch_rate_kd_ * snapshot.pitch_rate;
        const double roll_cmd =
            level_roll_pid_.update(roll_err) - level_roll_rate_kd_ * snapshot.roll_rate;
        if (!std::isfinite(pitch_cmd) || !std::isfinite(roll_cmd))
            return {};

        double m00 = 0.0, m01 = 0.0, m11 = 0.0;
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (!allowed[i])
                continue;
            m00 += kPitchSign[i] * kPitchSign[i];
            m01 += kPitchSign[i] * kRollSign[i];
            m11 += kRollSign[i] * kRollSign[i];
        }
        const double det = m00 * m11 - m01 * m01;
        if (std::abs(det) < 1e-9)
            return {};

        const double y0 = (m11 * pitch_cmd - m01 * roll_cmd) / det;
        const double y1 = (-m01 * pitch_cmd + m00 * roll_cmd) / det;

        CorrectionResult res;
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (allowed[i])
                res.velocity[i] = kPitchSign[i] * y0 + kRollSign[i] * y1;
        }
        res.valid = true;
        return res;
    }

    bool level_stable(
        const AxisSnapshot& snapshot, const std::array<double, kAxisCount>& correction,
        const std::array<bool, kAxisCount>& allowed) const {
        if (std::abs(snapshot.pitch - level_pitch_offset_) > level_pitch_tolerance_
            || std::abs(snapshot.roll - level_roll_offset_) > level_roll_tolerance_) {
            return false;
        }
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            if (allowed[i] && std::isfinite(correction[i])
                && std::abs(correction[i]) > level_correction_velocity_deadband_) {
                return false;
            }
        }
        return true;
    }

    std::size_t select_reference_axis(const AxisSnapshot& snapshot) const {
        std::size_t ref = kFrontLeft;
        double min_h = snapshot.angle[kFrontLeft] - zero_angle_[kFrontLeft];
        for (std::size_t i = 1; i < kAxisCount; ++i) {
            const double h = snapshot.angle[i] - zero_angle_[i];
            if (h < min_h) {
                min_h = h;
                ref = i;
            }
        }
        return ref;
    }

    void publish_raw_nan() {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            *cmd_velocities_[i] = kNan;
            *cmd_torque_limits_[i] = kNan;
        }
    }

    void publish_raw_velocities(const std::array<double, kAxisCount>& velocities) {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            *cmd_velocities_[i] = velocities[i];
            *cmd_torque_limits_[i] = std::isfinite(velocities[i]) ? chassis_torque_limit_ : kNan;
        }
    }

    void publish_protected(
        const std::array<double, kAxisCount>& velocities, const AxisSnapshot& snapshot) {
        for (std::size_t i = 0; i < kAxisCount; ++i) {
            double v = velocities[i];
            if (std::isfinite(v)) {
                v = std::clamp(v, -chassis_velocity_limit_, chassis_velocity_limit_);
                if (snapshot.has_axis_feedback && snapshot.bottom_limit[i] && v < 0.0)
                    v = kNan;
                if (zero_valid_ && snapshot.has_axis_feedback
                    && (snapshot.angle[i] - zero_angle_[i]) >= upper_soft_limit_angle_ && v > 0.0) {
                    v = kNan;
                }
            }
            *cmd_velocities_[i] = v;
            *cmd_torque_limits_[i] = std::isfinite(v) ? chassis_torque_limit_ : kNan;
        }
    }

    std::shared_ptr<CommandComponent> command_component_;

    uint32_t active_seq_{0};
    ActionType active_type_{ActionType::IDLE};
    uint64_t active_ticks_{0};
    MechStatus status_{MechStatus::IDLE};
    Stage stage_{Stage::NONE};

    std::array<double, kAxisCount> zero_angle_{};
    std::array<double, kAxisCount> pending_zero_angle_{kNan, kNan, kNan, kNan};
    std::array<bool, kAxisCount> zero_latched_{};
    std::array<int64_t, kAxisCount> axis_hold_ticks_{};
    std::array<bool, kAxisCount> rollback_done_{};
    bool zero_valid_{false};
    int64_t final_hold_ticks_{0};
    std::size_t reference_axis_{kNoAxis};
    int64_t settle_ticks_{0};

    double zero_down_speed_{2.0};
    double zero_rollback_speed_{2.0};
    double zero_rollback_angle_{12.566};
    int64_t zero_hold_ticks_{500};
    double level_descend_speed_{0.5};
    double upper_soft_limit_angle_{250.0};
    int64_t level_settle_ticks_{200};
    double level_pitch_tolerance_{0.01};
    double level_roll_tolerance_{0.01};
    double level_pitch_offset_{0.0};
    double level_roll_offset_{0.0};
    double level_correction_velocity_deadband_{0.02};
    double level_pitch_rate_kd_{0.0};
    double level_roll_rate_kd_{0.0};
    double chassis_velocity_limit_{3.0};
    double chassis_torque_limit_{1.0};
    LevelPid level_pitch_pid_;
    LevelPid level_roll_pid_;

    InputInterface<ActionCmd> command_input_;
    std::array<InputInterface<double>, kAxisCount> angles_;
    std::array<InputInterface<bool>, kAxisCount> bottom_limits_;
    InputInterface<double> pitch_;
    InputInterface<double> roll_;
    InputInterface<double> pitch_rate_;
    InputInterface<double> roll_rate_;

    std::array<OutputInterface<double>, kAxisCount> cmd_velocities_;
    std::array<OutputInterface<double>, kAxisCount> cmd_torque_limits_;
    OutputInterface<Feedback> feedback_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::ChassisActionComponent, rmcs_executor::Component)
