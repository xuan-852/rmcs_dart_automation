#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::v2 {

// ═════════════════════════════════════════════════════════════════════════════
// CarriageActionComponent
//   弹舱上层动作执行组件：接收 DartAgent 下发的 (seq, ActionType) 指令，
//   只负责动作状态机并向下层 CarriageNewController 输出目标速度或目标编码器位置。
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
        // ── 1. 反馈输入 ─────────────────────────────────────────────────────
        register_input("/dart/carriage_action/command", command_input_, false);
        register_input("/dart/carriage_motor/encoder_angle", encoder_angle_, false);
        register_input("/dart/carriage_motor/velocity", velocity_, false);
        register_input("/dart/micro_switch", micro_switch_, false);

        // ── 2. 下发给控制器的目标输出 ───────────────────────────────────────
        register_output("/dart/carriage_motor/cmd_velocity", cmd_velocity_, 0.0);
        register_output("/dart/carriage_motor/cmd_target_encoder", cmd_target_encoder_, int64_t{0});
        register_output("/dart/carriage_action/feedback", feedback_output_, Feedback{});

        // ── 3. 读取参数 ─────────────────────────────────────────────────────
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
        bind_or(velocity_, 0.0, "/dart/carriage_motor/velocity");
        bind_or(micro_switch_, false, "/dart/micro_switch");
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
    enum class HomePhase { kSeekSwitch, kSampleBackOff, kFinalBackOff };

    static int64_t abs_diff(int64_t a, int64_t b) { return a >= b ? a - b : b - a; }

    static int64_t rounded_div(int64_t sum, int count) {
        if (count <= 0)
            return 0;
        return sum >= 0 ? (sum + count / 2) / count : (sum - count / 2) / count;
    }

    void load_parameters() {
        std::string home_mode = "single";
        get_parameter_or("carriage_home_mode", home_mode, std::string{"single"});
        bool is_multi_sample = false;
        if (home_mode == "multi_sample") {
            is_multi_sample = true;
        } else if (home_mode != "single") {
            RCLCPP_ERROR(
                get_logger(),
                "[CarriageAction] unknown carriage_home_mode=\"%s\" (expected \"single\" or "
                "\"multi_sample\")",
                home_mode.c_str());
            throw std::invalid_argument("unknown carriage_home_mode: " + home_mode);
        }

        get_parameter_or("carriage_home_velocity", param_home_velocity_, 2.0);
        param_sample_velocity_ = param_home_velocity_;
        get_parameter("carriage_home_sample_velocity", param_sample_velocity_);
        if (std::abs(param_sample_velocity_) <= 1e-6)
            param_sample_velocity_ = param_home_velocity_;

        get_parameter_or("carriage_back_off_velocity", param_back_off_velocity_, -1.5);
        get_parameter_or("carriage_back_off_distance", param_back_off_distance_, int64_t{3000});

        int64_t sample_count = 3;
        get_parameter_or("carriage_home_sample_count", sample_count, int64_t{3});
        if (is_multi_sample) {
            const int64_t clamped =
                std::clamp<int64_t>(sample_count, 1, static_cast<int64_t>(kMaxSampleCount));
            if (clamped != sample_count) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] carriage_home_sample_count=%ld clamped to %ld",
                    static_cast<long>(sample_count), static_cast<long>(clamped));
            }
            param_home_sample_count_ = static_cast<int>(clamped);
        } else {
            param_home_sample_count_ = 1;
        }

        get_parameter_or(
            "carriage_home_sample_back_off_distance", param_sample_back_off_distance_,
            int64_t{1500});
        get_parameter_or("carriage_home_sample_tolerance", param_sample_tolerance_, int64_t{1000});

        int64_t max_retries = 5;
        get_parameter_or("carriage_home_max_retries", max_retries, int64_t{5});
        param_home_max_retries_ = static_cast<uint32_t>(std::max<int64_t>(max_retries, 0));

        get_parameter_or("carriage_position_tolerance", param_position_tolerance_, int64_t{100});
        int64_t settle_ticks = 500;
        get_parameter_or("carriage_position_settle_ticks", settle_ticks, int64_t{500});
        param_position_settle_ticks_ = static_cast<int>(std::max<int64_t>(settle_ticks, 1));

        RCLCPP_INFO(
            get_logger(),
            "[CarriageAction] home_mode=%s samples=%d v_home=%.2f v_sample=%.2f v_back=%.2f "
            "sample_back=%ld final_back=%ld tol=%ld max_retries=%u",
            home_mode.c_str(), param_home_sample_count_, param_home_velocity_,
            param_sample_velocity_, param_back_off_velocity_,
            static_cast<long>(param_sample_back_off_distance_),
            static_cast<long>(param_back_off_distance_), static_cast<long>(param_sample_tolerance_),
            param_home_max_retries_);
    }

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback, const char* name) {
        if (iface.ready())
            return;
        iface.make_and_bind_directly(T(std::forward<V>(fallback)));
        RCLCPP_WARN(get_logger(), "Failed to fetch \"%s\". Set to default.", name);
    }

    // 新命令到来时执行一次初始化，并运行第 1 帧动作
    MechStatus start_action(const ActionCmd& cmd) {
        switch (active_type_) {
        case ActionType::IDLE:
            return MechStatus::IDLE;

        case ActionType::HOLD:
            drive_hold();
            return MechStatus::SUCCEEDED;

        case ActionType::HOME:
            reset_home_state();
            if (*micro_switch_) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] micro_switch already active at HOME start (encoder=%ld), "
                    "backing off to clear switch first",
                    static_cast<long>(*encoder_angle_));
                begin_back_off(*encoder_angle_, HomePhase::kSampleBackOff);
            }
            return run_home();

        case ActionType::GOTO:
            if (!calibrated_) {
                drive_hold();
                RCLCPP_ERROR(
                    get_logger(), "[CarriageAction] GOTO rejected: carriage not calibrated");
                return MechStatus::FAILED;
            }
            goto_target_rel_ = cmd.target_encoder;
            goto_settle_count_ = 0;
            return run_goto();

        case ActionType::CALIBRATE:
            if (home_hit_valid_) {
                calib_zero_offset_ = home_hit_encoder_;
                RCLCPP_INFO(
                    get_logger(),
                    "[CarriageAction] calibrated zero at switch hit encoder=%ld (current=%ld)",
                    static_cast<long>(calib_zero_offset_), static_cast<long>(*encoder_angle_));
            } else {
                calib_zero_offset_ = *encoder_angle_;
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] calibrated zero at current encoder=%ld (no prior HOME)",
                    static_cast<long>(calib_zero_offset_));
            }
            calibrated_ = true;
            return run_calibrate();
        }
        return MechStatus::IDLE;
    }

    // 动作处于 BUSY 时每 1ms 推进一帧
    MechStatus tick_action() {
        switch (active_type_) {
        case ActionType::HOME: return run_home();
        case ActionType::GOTO: return run_goto();
        case ActionType::CALIBRATE: return run_calibrate();
        default: return status_;
        }
    }

    // ── 动作：微动开关归零（支持 single / multi_sample 统一状态机）───────────
    void reset_home_state() {
        home_phase_ = HomePhase::kSeekSwitch;
        home_target_samples_ = param_home_sample_count_;
        home_sample_count_ = 0;
        home_sample_sum_ = 0;
        home_first_sample_ = 0;
        home_min_sample_ = 0;
        home_max_sample_ = 0;
        home_retry_count_ = 0;
        home_backoff_start_encoder_ = 0;
        home_hit_encoder_ = 0;
        home_hit_valid_ = false;
        home_switch_confirm_ticks_ = 0;
        home_samples_.fill(0);
    }

    void begin_back_off(int64_t start_encoder, HomePhase next_phase) {
        home_phase_ = next_phase;
        home_backoff_start_encoder_ = start_encoder;
        home_switch_confirm_ticks_ = 0;
    }

    MechStatus run_home() {
        if (home_phase_ == HomePhase::kSeekSwitch)
            return run_home_seek();
        if (home_phase_ == HomePhase::kSampleBackOff)
            return run_home_sample_back_off();
        return run_home_final_back_off();
    }

    MechStatus run_home_seek() {
        const double seek_vel =
            (home_sample_count_ == 0) ? param_home_velocity_ : param_sample_velocity_;
        drive_velocity(seek_vel);

        if (!*micro_switch_) {
            if (home_switch_confirm_ticks_ > 0) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] micro_switch glitch ignored (%u ticks at encoder=%ld)",
                    home_switch_confirm_ticks_, static_cast<long>(*encoder_angle_));
                home_switch_confirm_ticks_ = 0;
            }
            if (active_ticks_ % 1000 == 0) {
                RCLCPP_INFO(
                    get_logger(), "[CarriageAction] seeking (%d/%d): encoder=%ld vel=%.3f",
                    home_sample_count_ + 1, home_target_samples_,
                    static_cast<long>(*encoder_angle_), *velocity_);
            }
            return MechStatus::BUSY;
        }

        if (++home_switch_confirm_ticks_ < kSwitchConfirmTicks)
            return MechStatus::BUSY;

        return handle_switch_sample(*encoder_angle_);
    }

    MechStatus handle_switch_sample(int64_t sample) {
        if (home_sample_count_ == 0) {
            home_first_sample_ = sample;
            home_min_sample_ = sample;
            home_max_sample_ = sample;
        } else if (param_sample_tolerance_ > 0) {
            const int64_t deviation = abs_diff(sample, home_first_sample_);
            if (deviation > param_sample_tolerance_) {
                ++home_retry_count_;
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] sample discarded: dev=%ld > tol=%ld "
                    "(sample=%ld, ref=%ld, retry=%u/%u)",
                    static_cast<long>(deviation), static_cast<long>(param_sample_tolerance_),
                    static_cast<long>(sample), static_cast<long>(home_first_sample_),
                    home_retry_count_, param_home_max_retries_);
                if (home_retry_count_ > param_home_max_retries_) {
                    drive_hold();
                    RCLCPP_ERROR(
                        get_logger(),
                        "[CarriageAction] multi_sample max retries exceeded (%u), aborting HOME",
                        param_home_max_retries_);
                    return MechStatus::FAILED;
                }
                begin_back_off(sample, HomePhase::kSampleBackOff);
                drive_velocity(param_back_off_velocity_);
                return MechStatus::BUSY;
            }
        }

        if (home_sample_count_ < static_cast<int>(home_samples_.size()))
            home_samples_[static_cast<std::size_t>(home_sample_count_)] = sample;
        home_sample_sum_ += sample;
        home_min_sample_ = std::min(home_min_sample_, sample);
        home_max_sample_ = std::max(home_max_sample_, sample);
        ++home_sample_count_;

        if (home_sample_count_ < home_target_samples_) {
            RCLCPP_INFO(
                get_logger(),
                "[CarriageAction] home sample %d/%d at encoder=%ld, backing off for next pass",
                home_sample_count_, home_target_samples_, static_cast<long>(sample));
            begin_back_off(sample, HomePhase::kSampleBackOff);
            drive_velocity(param_back_off_velocity_);
            return MechStatus::BUSY;
        }

        home_hit_encoder_ = rounded_div(home_sample_sum_, home_sample_count_);
        home_hit_valid_ = true;
        log_home_samples_summary();
        if (param_back_off_distance_ <= 0) {
            drive_hold();
            return MechStatus::SUCCEEDED;
        }
        begin_back_off(sample, HomePhase::kFinalBackOff);
        drive_velocity(param_back_off_velocity_);
        return MechStatus::BUSY;
    }

    void log_home_samples_summary() const {
        const char* tail = param_back_off_distance_ <= 0 ? "holding at trigger" : "backing off";
        if (home_target_samples_ <= 1) {
            RCLCPP_INFO(
                get_logger(), "[CarriageAction] switch hit at encoder=%ld, %s",
                static_cast<long>(home_hit_encoder_), tail);
            return;
        }

        char buf[256]{};
        int offset = 0;
        const int count = std::min(home_sample_count_, static_cast<int>(home_samples_.size()));
        for (int i = 0; i < count && offset < static_cast<int>(sizeof(buf)) - 2; ++i) {
            const int written = std::snprintf(
                buf + offset, sizeof(buf) - static_cast<std::size_t>(offset), "%s%ld",
                i == 0 ? "" : ", ", static_cast<long>(home_samples_[static_cast<std::size_t>(i)]));
            if (written > 0)
                offset += written;
        }
        const int64_t spread = home_max_sample_ - home_min_sample_;
        RCLCPP_INFO(
            get_logger(),
            "[CarriageAction] multi_sample home hit: avg=%ld samples=[%s] spread=%ld retries=%u, "
            "%s",
            static_cast<long>(home_hit_encoder_), buf, static_cast<long>(spread),
            home_retry_count_, tail);
    }

    MechStatus run_home_sample_back_off() {
        drive_velocity(param_back_off_velocity_);
        const int64_t moved = abs_diff(*encoder_angle_, home_backoff_start_encoder_);
        const int64_t target_dist = param_sample_back_off_distance_ >= 0
                                      ? param_sample_back_off_distance_
                                      : -param_sample_back_off_distance_;

        if (!*micro_switch_)
            ++home_switch_confirm_ticks_;
        else
            home_switch_confirm_ticks_ = 0;

        if (moved >= target_dist && home_switch_confirm_ticks_ >= kSwitchReleaseConfirmTicks) {
            home_phase_ = HomePhase::kSeekSwitch;
            home_switch_confirm_ticks_ = 0;
            return MechStatus::BUSY;
        }
        if (active_ticks_ % 1000 == 0) {
            RCLCPP_INFO(
                get_logger(),
                "[CarriageAction] sample back-off: %ld / %ld counts (switch=%s)",
                static_cast<long>(moved), static_cast<long>(target_dist),
                *micro_switch_ ? "PRESSED" : "released");
        }
        return MechStatus::BUSY;
    }

    MechStatus run_home_final_back_off() {
        if (param_back_off_distance_ <= 0) {
            drive_hold();
            return MechStatus::SUCCEEDED;
        }
        drive_velocity(param_back_off_velocity_);
        const int64_t current = *encoder_angle_;
        const int64_t moved = abs_diff(current, home_backoff_start_encoder_);
        const int64_t target_dist = param_back_off_distance_;
        if (moved >= target_dist) {
            drive_hold();
            if (*micro_switch_) {
                RCLCPP_WARN(
                    get_logger(),
                    "[CarriageAction] final back-off %ld counts finished but micro_switch is still "
                    "PRESSED (consider increasing carriage_back_off_distance)",
                    static_cast<long>(moved));
            }
            RCLCPP_INFO(
                get_logger(), "[CarriageAction] backed off %ld counts (encoder=%ld), done",
                static_cast<long>(moved), static_cast<long>(current));
            return MechStatus::SUCCEEDED;
        }
        if (active_ticks_ % 1000 == 0) {
            RCLCPP_INFO(
                get_logger(), "[CarriageAction] backing off: %ld / %ld counts",
                static_cast<long>(moved), static_cast<long>(target_dist));
        }
        return MechStatus::BUSY;
    }

    // ── 动作：下发目标编码器位置，由下层 CarriageNewController 跑位置闭环 ───
    MechStatus run_goto() {
        const int64_t target_encoder = calib_zero_offset_ + goto_target_rel_;
        drive_position(target_encoder);

        const int64_t error = *encoder_angle_ - target_encoder;
        const int64_t abs_err = error >= 0 ? error : -error;
        const int64_t tol =
            param_position_tolerance_ >= 0 ? param_position_tolerance_ : -param_position_tolerance_;
        if (abs_err <= tol) {
            if (++goto_settle_count_ >= param_position_settle_ticks_) {
                drive_hold();
                return MechStatus::SUCCEEDED;
            }
        } else {
            goto_settle_count_ = 0;
        }
        return MechStatus::BUSY;
    }

    // ── 动作：标零（维持数 tick 保持静止，零点已在 start_action 锁存）────────
    MechStatus run_calibrate() {
        drive_hold();
        return active_ticks_ >= kCalibrateHoldTicks ? MechStatus::SUCCEEDED : MechStatus::BUSY;
    }

    // ── 底层输出收口（定速写有限速度；定位写目标编码器并将速度置 NaN）───────
    void drive_velocity(double velocity) { *cmd_velocity_ = velocity; }

    void drive_hold() { drive_velocity(0.0); }

    void drive_position(int64_t target_encoder) {
        *cmd_target_encoder_ = target_encoder;
        *cmd_velocity_ = std::numeric_limits<double>::quiet_NaN();
    }

    static constexpr uint64_t kCalibrateHoldTicks = 5;

    // ── 参数 ────────────────────────────────────────────────────────────────
    static constexpr int kMaxSampleCount = 16;
    double param_home_velocity_{2.0};
    double param_sample_velocity_{2.0};
    double param_back_off_velocity_{-1.5};
    int64_t param_back_off_distance_{3000};
    int param_home_sample_count_{1};
    int64_t param_sample_back_off_distance_{1500};
    int64_t param_sample_tolerance_{1000};
    uint32_t param_home_max_retries_{5};
    int64_t param_position_tolerance_{100};
    int param_position_settle_ticks_{500};

    // ── 任务调度状态 ────────────────────────────────────────────────────────
    uint32_t active_seq_{0};
    ActionType active_type_{ActionType::IDLE};
    uint64_t active_ticks_{0};
    MechStatus status_{MechStatus::IDLE};

    // ── 归零状态 ────────────────────────────────────────────────────────────
    static constexpr uint32_t kSwitchConfirmTicks = 30;
    static constexpr uint32_t kSwitchReleaseConfirmTicks = 10;
    HomePhase home_phase_{HomePhase::kSeekSwitch};
    int home_target_samples_{1};
    int home_sample_count_{0};
    int64_t home_sample_sum_{0};
    int64_t home_first_sample_{0};
    int64_t home_min_sample_{0};
    int64_t home_max_sample_{0};
    uint32_t home_retry_count_{0};
    int64_t home_backoff_start_encoder_{0};
    std::array<int64_t, kMaxSampleCount> home_samples_{};
    int64_t home_hit_encoder_{0};
    bool home_hit_valid_{false};
    uint32_t home_switch_confirm_ticks_{0};

    // ── 定位状态 ────────────────────────────────────────────────────────────
    int64_t goto_target_rel_{0};
    int goto_settle_count_{0};

    // ── 软件虚拟零点 ────────────────────────────────────────────────────────
    int64_t calib_zero_offset_{0};
    bool calibrated_{false};

    // ── 输入接口 ────────────────────────────────────────────────────────────
    InputInterface<ActionCmd> command_input_;
    InputInterface<int64_t> encoder_angle_;
    InputInterface<double> velocity_;
    InputInterface<bool> micro_switch_;

    // ── 输出接口 ────────────────────────────────────────────────────────────
    OutputInterface<double> cmd_velocity_;
    OutputInterface<int64_t> cmd_target_encoder_;
    OutputInterface<Feedback> feedback_output_;
};

} // namespace rmcs_dart_guidance::v2

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmcs_dart_guidance::v2::CarriageActionComponent, rmcs_executor::Component)
