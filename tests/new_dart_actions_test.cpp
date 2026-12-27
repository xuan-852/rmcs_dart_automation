// Real rmcs_executor + real Belt/Filling action components & thin controller, simulated plant.
// No USB, motor, firmware or hardware required.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include "controller/dart/filling_new_controller.cpp"
#include "manager/new_dart/belt_action_component.cpp"
#include "manager/new_dart/filling_action_component.cpp"

#include "controller/dart/manual_dispatch.hpp"
#include "executor.hpp"
#include "rmcs_dart_guidance/new_dart/new_dart_tasks.hpp"

namespace {

using namespace rmcs_dart_guidance::v2;
namespace manager = rmcs_dart_guidance::manager;

using BeltType = rmcs_dart_guidance::msg::BeltActionType;
using FillingType = rmcs_dart_guidance::msg::FillingActionType;
using MechStatus = rmcs_dart_guidance::msg::MechanismStatus;
using ActionStatus = rmcs_dart_guidance::manager::ActionStatus;
using ManualSnapshot = rmcs_core::controller::dart::ManualSnapshot;

void check(bool ok, const char* reason) {
    if (!ok) {
        std::fprintf(stderr, "new_dart_actions_test FAILED: %s\n", reason);
        std::_Exit(EXIT_FAILURE);
    }
}

class SimPlant final : public rmcs_executor::Component {
public:
    double left_angle{12.3};
    double right_angle{-5.7};
    bool force_disabled{false};

    SimPlant() {
        register_output("/dart/manual/snapshot", manual_out_, ManualSnapshot{});
        register_output("/dart/belt/left_motor/angle", belt_l_angle_out_, 0.0);
        register_output("/dart/belt/right_motor/angle", belt_r_angle_out_, 0.0);
        register_output("/dart/belt/stalled", belt_stalled_out_, false);
        register_output("/dart/filling_lift/left_motor/velocity", lk_l_vel_out_, 0.0);
        register_output("/dart/filling_lift/right_motor/velocity", lk_r_vel_out_, 0.0);
        register_output("/dart/filling_lift/left_motor/torque", lk_l_tq_out_, 0.0);
        register_output("/dart/filling_lift/right_motor/torque", lk_r_tq_out_, 0.0);

        register_input("/dart/belt/left_motor/target_angle", belt_l_target_in_, false);
        register_input("/dart/belt/right_motor/target_angle", belt_r_target_in_, false);
        register_input("/dart/belt/left_motor/direct_velocity", belt_l_direct_in_, false);
        register_input("/dart/belt/right_motor/direct_velocity", belt_r_direct_in_, false);
        register_input("/dart/filling_lift/left_motor/control_velocity", lk_l_cv_in_, false);
        register_input("/dart/filling_lift/right_motor/control_velocity", lk_r_cv_in_, false);
        register_input("/dart/filling_lift/left_motor/control_torque", lk_l_ct_in_, false);
        register_input("/dart/filling_lift/right_motor/control_torque", lk_r_ct_in_, false);
    }

    void before_updating() override {
        bind_or(belt_l_target_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(belt_r_target_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(belt_l_direct_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(belt_r_direct_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(lk_l_cv_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(lk_r_cv_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(lk_l_ct_in_, std::numeric_limits<double>::quiet_NaN());
        bind_or(lk_r_ct_in_, std::numeric_limits<double>::quiet_NaN());
    }

    void update() override {
        simulate_belt_axis(*belt_l_direct_in_, *belt_l_target_in_, left_angle);
        simulate_belt_axis(*belt_r_direct_in_, *belt_r_target_in_, right_angle);
        *belt_l_angle_out_ = left_angle;
        *belt_r_angle_out_ = right_angle;
        *belt_stalled_out_ = false;

        const double lc = *lk_l_cv_in_;
        const double lt = *lk_l_ct_in_;
        const bool disabled_or_nan =
            force_disabled || !std::isfinite(lc) || !std::isfinite(lt);

        if (!disabled_or_nan && std::abs(lc) > 0.5) {
            ++drive_ticks_;
            if (drive_ticks_ > 360)
                limit_hit_ = true; // 越过起步宽限后撞到机械限位
            limit_clear_ticks_ = 0;
        } else {
            drive_ticks_ = 0;
            if (limit_hit_ && ++limit_clear_ticks_ > 5) {
                limit_hit_ = false;
                limit_clear_ticks_ = 0;
            }
        }

        if (disabled_or_nan) {
            lk_l_vel = lk_r_vel = 0.0;
            lk_l_tq = lk_r_tq = 0.0;
        } else if (limit_hit_) {
            lk_l_vel = lk_r_vel = 0.0;
            lk_l_tq = lk_r_tq = 1.5;
        } else {
            lk_l_vel = lc;
            lk_r_vel = *lk_r_cv_in_;
            lk_l_tq = lk_r_tq = 0.05;
        }

        *lk_l_vel_out_ = lk_l_vel;
        *lk_r_vel_out_ = lk_r_vel;
        *lk_l_tq_out_ = lk_l_tq;
        *lk_r_tq_out_ = lk_r_tq;

        ManualSnapshot snap{};
        snap.enabled = !force_disabled;
        snap.left = snap.right = rmcs_msgs::Switch::MIDDLE;
        *manual_out_ = snap;
    }

private:
    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& fallback) {
        if (!iface.ready())
            iface.make_and_bind_directly(T(std::forward<V>(fallback)));
    }

    static void simulate_belt_axis(double direct_vel, double target, double& angle) {
        constexpr double kStep = 0.8;
        if (std::isfinite(direct_vel)) {
            angle += direct_vel * 0.0002;
        } else if (std::isfinite(target)) {
            angle += std::clamp(target - angle, -kStep, kStep);
        }
    }

    OutputInterface<double> belt_l_angle_out_, belt_r_angle_out_;
    OutputInterface<bool> belt_stalled_out_;
    OutputInterface<double> lk_l_vel_out_, lk_r_vel_out_, lk_l_tq_out_, lk_r_tq_out_;
    OutputInterface<ManualSnapshot> manual_out_;

    InputInterface<double> belt_l_target_in_, belt_r_target_in_, belt_l_direct_in_, belt_r_direct_in_;
    InputInterface<double> lk_l_cv_in_, lk_r_cv_in_, lk_l_ct_in_, lk_r_ct_in_;

    double lk_l_vel{0.0}, lk_r_vel{0.0}, lk_l_tq{0.0}, lk_r_tq{0.0};
    int drive_ticks_{0}, limit_clear_ticks_{0};
    bool limit_hit_{false};
};

class TestDriver final : public rmcs_executor::Component {
    class Cmd final : public rmcs_executor::Component {
    public:
        void update() override {}
    };

public:
    explicit TestDriver(SimPlant* plant)
        : plant_(plant)
        , cmd_partner_(create_partner_component<Cmd>(get_component_name() + "_command"))
        , belt_(*this, *cmd_partner_, "/dart/belt_action")
        , carriage_(*this, *cmd_partner_, "/dart/carriage_action")
        , filling_(*this, *cmd_partner_, "/dart/filling_action")
        , chassis_(*this, *cmd_partner_, "/dart/chassis_action")
        , trigger_(*cmd_partner_, "/dart/trigger_servo") {
        register_input("/dart/belt/left_motor/target_angle", l_tgt_, false);
        register_input("/dart/belt/right_motor/target_angle", r_tgt_, false);
        register_input("/dart/belt/left_motor/direct_velocity", l_dir_, false);
        register_input("/dart/trigger_servo/cmd_value", trig_cmd_, false);
        register_input("/dart/filling_servo/value", servo_val_, false);
        register_input("/dart/filling_lift/left_motor/control_velocity", lk_cv_, false);
        register_input("/dart/filling_lift/left_motor/control_torque", lk_ct_, false);

        settings_.dart_count = 4;
        settings_.belt_trigger_distance = 50.5;
        settings_.belt_bottom_angle = -45.0;
        settings_.belt_above_lk_angle = -20.0;
        settings_.filling_enabled = true;
        settings_.filling_slide_delay_ticks = 30;
        settings_.trigger_lock_settle_ticks = 10;
        settings_.trigger_fire_settle_ticks = 12;
        settings_.action_timeout_ticks = 10000;
        settings_.home_timeout_ticks = 10000;
    }

    void before_updating() override {
        belt_.bind_optional(rclcpp::get_logger("new_dart_test"));
        carriage_.bind_optional(rclcpp::get_logger("new_dart_test"));
        filling_.bind_optional(rclcpp::get_logger("new_dart_test"));
        chassis_.bind_optional(rclcpp::get_logger("new_dart_test"));
        bind_or(l_tgt_, kNan);
        bind_or(r_tgt_, kNan);
        bind_or(l_dir_, kNan);
        bind_or(trig_cmd_, 1.0);
        bind_or(servo_val_, 1.0);
        bind_or(lk_cv_, 0.0);
        bind_or(lk_ct_, 0.0);
    }

    void update() override {
        if (++tick_ > 200000)
            check(false, "global watchdog timeout");

        switch (stage_) {
        case 0:
            if (!init_checked_) {
                check(
                    rmcs_dart_guidance::v2::make_task(
                        "no-such-command", belt_, carriage_, filling_, chassis_, trigger_,
                        runtime_state_, settings_)
                        == nullptr,
                    "unknown task must return nullptr");
                init_checked_ = true;
            }
            if (!current_) {
                current_ = std::make_shared<BeltSeq>(
                    "goto_before_calib", belt_, BeltType::GOTO, 2000, -10.0);
                first_ = true;
            }
            if (run_until_done(false)) {
                current_.reset();
                stage_ = 1;
            }
            break;

        case 1:
            if (!current_) {
                current_ = std::make_shared<BeltSeq>(
                    "belt_calib", belt_, BeltType::CALIBRATE, 2000, 0.0);
                first_ = true;
            }
            if (run_until_done(true)) {
                zero_l_ = plant_->left_angle;
                zero_r_ = plant_->right_angle;
                check(std::abs(zero_l_ - 12.3) < 1e-9 && std::abs(zero_r_ + 5.7) < 1e-9,
                      "software zero did not latch current angle");
                current_.reset();
                stage_ = 2;
            }
            break;

        case 2:
            if (!current_) {
                current_ = std::make_shared<BeltSeq>(
                    "goto_rel_minus40", belt_, BeltType::GOTO, 4000, -40.0);
                first_ = true;
                post_hold_ = 0;
            }
            {
                const auto st = first_ ? current_->tick_first() : current_->tick();
                first_ = false;
                check(st != ActionStatus::FAILURE, "GOTO(-40) failed unexpectedly");
                if (current_->elapsed_ticks() >= 5)
                    check_goto_target(-40.0);
                if (st == ActionStatus::RUNNING)
                    return;
                current_->finish_success();
            }
            if (post_hold_ < 30) {
                check_goto_target(-40.0);
                ++post_hold_;
                return;
            }
            current_.reset();
            stage_ = 3;
            break;

        case 3:
            if (!current_) {
                current_ = std::make_shared<BeltSeq>(
                    "goto_zero", belt_, BeltType::GOTO, 4000, 0.0);
                first_ = true;
            }
            if (run_until_done(true)) {
                check(std::abs(plant_->left_angle - zero_l_) < 1e-3,
                      "GOTO(0) did not return to software zero");
                current_.reset();
                stage_ = 4;
            }
            break;

        case 4:
            if (!current_) {
                runtime_state_.fire_count = 0;
                cstep_ = 0;
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-cycle", belt_, carriage_, filling_, chassis_, trigger_, runtime_state_,
                    settings_);
                check(current_ != nullptr, "dart-cycle make_task null");
                first_ = true;
            }
            observe_cycle();
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 1, "dart-cycle fire_count != 1");
                check(cstep_ == 8 && fire_seen_, "dart-cycle milestones not all observed in order");
                current_.reset();
                stage_ = 5;
            }
            break;

        case 5:
            if (!current_) {
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-launch-prepare", belt_, carriage_, filling_, chassis_, trigger_,
                    runtime_state_, settings_);
                check(current_ != nullptr, "prepare make_task null");
                first_ = true;
            }
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 1, "prepare must not increment fire_count");
                check(*trig_cmd_ > 0.5, "trigger should remain locked after prepare");
                check(std::abs(*l_tgt_ - zero_l_) < 1e-6, "belt target should be zero after prepare");
                current_.reset();
                stage_ = 6;
            }
            break;

        case 6:
            if (!current_) {
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-fire", belt_, carriage_, filling_, chassis_, trigger_, runtime_state_,
                    settings_);
                check(current_ != nullptr, "fire make_task null");
                first_ = true;
            }
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 2, "split fire_count != 2");
                check(*trig_cmd_ < 0.5, "trigger should be free after fire");
                current_.reset();
                stage_ = 7;
                stage_ticks_ = 0;
            }
            break;

        case 7:
            plant_->force_disabled = true;
            ++stage_ticks_;
            if (stage_ticks_ >= 5) {
                check(std::isnan(*lk_cv_) && std::isnan(*lk_ct_), "disabled LK must output NaN vel/torque");
                check(*servo_val_ > 0.5, "disabled filling servo must return block position");
            }
            if (stage_ticks_ >= 30) {
                std::puts("new_dart_actions_test PASSED.");
                rclcpp::shutdown();
            }
            break;
        }
    }

private:
    using BeltSeq = SeqCommandAction<BeltActionResource, BeltType>;

    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& v) {
        if (!iface.ready())
            iface.make_and_bind_directly(T(std::forward<V>(v)));
    }

    bool run_until_done(bool expect_ok) {
        const ActionStatus st = first_ ? current_->tick_first() : current_->tick();
        first_ = false;
        if (st == ActionStatus::RUNNING)
            return false;
        if (st == ActionStatus::SUCCESS) {
            check(expect_ok, "action unexpectedly SUCCEEDED");
            current_->finish_success();
        } else {
            check(!expect_ok, "action FAILED");
            current_->finish_failure();
        }
        return true;
    }

    static bool near(double a, double b, double eps = 1e-6) { return std::abs(a - b) <= eps; }

    void check_goto_target(double rel) {
        check(near(*l_tgt_, zero_l_ + rel) && near(*r_tgt_, zero_r_ + rel),
              "GOTO target_angle must equal software zero + relative target");
        check(std::isnan(*l_dir_) && std::isfinite(*l_tgt_),
              "GOTO must keep planner position mode (direct_velocity NaN)");
    }

    void observe_cycle() {
        const double bottom_t = zero_l_ + settings_.belt_bottom_angle;
        const double above_t = zero_l_ + settings_.belt_above_lk_angle;
        const double fire_t = zero_l_ - std::abs(settings_.belt_trigger_distance);

        switch (cstep_) {
        case 0:
            if (near(*l_tgt_, bottom_t) && *servo_val_ > 0.5)
                cstep_ = 1;
            break;
        case 1:
            if (*lk_cv_ < -0.1) {
                saw_lk_down_ = true;
                cstep_ = 2;
            }
            break;
        case 2:
            if (saw_lk_down_ && std::abs(*lk_cv_) < 0.05)
                lk_down_stopped_ = true;
            if (near(*l_tgt_, above_t)) {
                check(saw_lk_down_ && lk_down_stopped_,
                      "belt lifted above LK before LK reached bottom limit");
                cstep_ = 3;
            }
            break;
        case 3:
            if (*lk_cv_ > 0.1)
                saw_lk_up_ = true;
            if (saw_lk_up_ && std::abs(*lk_cv_) < 0.05)
                lk_up_stopped_ = true;
            if (*servo_val_ < 0.5) {
                check(saw_lk_up_ && lk_up_stopped_,
                      "servo released before LK returned to top limit");
                check(near(*l_tgt_, above_t), "belt left above-LK target during LK return");
                servo_rel_tick_ = tick_;
                cstep_ = 4;
            }
            break;
        case 4:
            if (near(*l_tgt_, fire_t)) {
                check(tick_ - servo_rel_tick_ >= static_cast<uint64_t>(settings_.filling_slide_delay_ticks),
                      "belt left for fire position before slide delay");
                cstep_ = 5;
            }
            break;
        case 5:
            if (*trig_cmd_ > 0.5) {
                check(near(*l_tgt_, fire_t), "trigger locked while belt target not at fire position");
                cstep_ = 6;
            }
            break;
        case 6:
            if (near(*l_tgt_, zero_l_)) {
                check(*trig_cmd_ > 0.5, "trigger unlocked while belt returning zero");
                cstep_ = 7;
            }
            break;
        case 7:
            if (*trig_cmd_ < 0.5) {
                check(std::abs(plant_->left_angle - zero_l_) < 0.05,
                      "trigger fired before belt returned to software zero");
                fire_seen_ = true;
                cstep_ = 8;
            }
            break;
        default: break;
        }
    }

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    SimPlant* plant_;
    std::shared_ptr<Cmd> cmd_partner_;
    BeltActionResource belt_;
    CarriageActionResource carriage_;
    FillingActionResource filling_;
    ChassisActionResource chassis_;
    TriggerServoResource trigger_;

    InputInterface<double> l_tgt_, r_tgt_, l_dir_, trig_cmd_, servo_val_, lk_cv_, lk_ct_;

    rmcs_dart_guidance::manager::ManagerRuntimeState runtime_state_;
    NewDartSettings settings_;
    std::shared_ptr<manager::IAction> current_;
    bool first_{true};
    bool init_checked_{false};

    uint64_t tick_{0}, stage_ticks_{0}, post_hold_{0};
    int stage_{0}, cstep_{0};
    double zero_l_{0.0}, zero_r_{0.0};
    bool saw_lk_down_{false}, lk_down_stopped_{false}, saw_lk_up_{false}, lk_up_stopped_{false};
    bool fire_seen_{false};
    uint64_t servo_rel_tick_{0};
};

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor ros;
    rmcs_executor::Executor executor("dart_action_test", ros);

    using Component = rmcs_executor::Component;
    Component::initializing_component_name = "plant";
    auto plant = std::make_shared<SimPlant>();
    executor.add_component(plant);

    Component::initializing_component_name = "filling_controller";
    auto filling_ctrl = std::make_shared<rmcs_core::controller::dart::FillingNewController>();
    executor.add_component(filling_ctrl);

    Component::initializing_component_name = "filling_action";
    auto filling_action = std::make_shared<rmcs_dart_guidance::v2::FillingActionComponent>();
    executor.add_component(filling_action);

    Component::initializing_component_name = "belt_action";
    auto belt_action = std::make_shared<rmcs_dart_guidance::v2::BeltActionComponent>();
    executor.add_component(belt_action);

    Component::initializing_component_name = "driver";
    auto driver = std::make_shared<TestDriver>(plant.get());
    executor.add_component(driver);

    executor.start();
    while (rclcpp::ok())
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return 0;
}
