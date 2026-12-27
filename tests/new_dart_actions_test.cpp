// 通过 pluginlib 按类名加载真实组件插件，外接与 launcher 同构的“状态主组件 + 命令伴生组件”模拟硬件。
// 不需要 USB、实机或固件；测试只依赖插件名、公共任务头和黑板接口名，不包含任何 .cpp。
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

#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>

#include "controller/dart/manual_dispatch.hpp"
#include "executor.hpp"
#include "rmcs_dart_guidance/new_dart/new_dart_tasks.hpp"

namespace {

using namespace rmcs_dart_guidance::v2;
namespace manager = rmcs_dart_guidance::manager;

using Component = rmcs_executor::Component;
using ActionStatus = rmcs_dart_guidance::manager::ActionStatus;
using ManualSnapshot = rmcs_core::controller::dart::ManualSnapshot;

void check(bool ok, const char* reason) {
    if (!ok) {
        std::fprintf(stderr, "new_dart_actions_test FAILED: %s\n", reason);
        std::_Exit(EXIT_FAILURE);
    }
}

// 模拟硬件内部共享的普通状态缓存（相当于真实硬件的命令缓存区，不走接口避免成环）
struct SimBus {
    double left_angle{12.3};
    double right_angle{-5.7};
    double left_cmd_angle{0.0}, right_cmd_angle{0.0};
    double left_direct_vel{0.0}, right_direct_vel{0.0};
    double lk_vel_cmd{0.0};
    bool force_disabled{false};
};

class SimHardwareCommand final : public Component {
public:
    explicit SimHardwareCommand(std::shared_ptr<SimBus> bus)
        : bus_(std::move(bus)) {
        register_input("/dart/belt/left_motor/target_angle", l_tgt_, false);
        register_input("/dart/belt/right_motor/target_angle", r_tgt_, false);
        register_input("/dart/belt/left_motor/direct_velocity", l_dir_, false);
        register_input("/dart/belt/right_motor/direct_velocity", r_dir_, false);
        register_input("/dart/filling_lift/left_motor/control_velocity", lk_cv_, false);
    }

    void before_updating() override {
        bind_nan(l_tgt_);
        bind_nan(r_tgt_);
        bind_nan(l_dir_);
        bind_nan(r_dir_);
        bind_nan(lk_cv_);
    }

    void update() override {
        bus_->left_cmd_angle = *l_tgt_;
        bus_->right_cmd_angle = *r_tgt_;
        bus_->left_direct_vel = *l_dir_;
        bus_->right_direct_vel = *r_dir_;
        bus_->lk_vel_cmd = *lk_cv_;
    }

private:
    static void bind_nan(InputInterface<double>& i) {
        if (!i.ready())
            i.make_and_bind_directly(std::numeric_limits<double>::quiet_NaN());
    }

    std::shared_ptr<SimBus> bus_;
    InputInterface<double> l_tgt_, r_tgt_, l_dir_, r_dir_, lk_cv_;
};

class SimHardware final : public Component {
public:
    SimHardware()
        : bus_(std::make_shared<SimBus>())
        , command_partner_(create_partner_component<SimHardwareCommand>("sim_hardware_command", bus_)) {
        register_output("/dart/belt/left_motor/angle", belt_l_angle_, 0.0);
        register_output("/dart/belt/right_motor/angle", belt_r_angle_, 0.0);
        register_output("/dart/belt/stalled", belt_stalled_, false);
        register_output("/dart/filling_lift/left_motor/velocity", lk_l_vel_, 0.0);
        register_output("/dart/filling_lift/right_motor/velocity", lk_r_vel_, 0.0);
        register_output("/dart/filling_lift/left_motor/torque", lk_l_tq_, 0.0);
        register_output("/dart/filling_lift/right_motor/torque", lk_r_tq_, 0.0);
        register_output("/dart/manual/snapshot", manual_snap_, ManualSnapshot{});
    }

    std::shared_ptr<SimBus> bus() const { return bus_; }

    void update() override {
        simulate_belt(bus_->left_direct_vel, bus_->left_cmd_angle, bus_->left_angle);
        simulate_belt(bus_->right_direct_vel, bus_->right_cmd_angle, bus_->right_angle);
        *belt_l_angle_ = bus_->left_angle;
        *belt_r_angle_ = bus_->right_angle;
        *belt_stalled_ = false;

        const double lv = bus_->lk_vel_cmd;
        if (std::isfinite(lv) && std::abs(lv) > 0.5) {
            ++drive_ticks_;
            if (drive_ticks_ > 360)
                limit_hit_ = true; // 模拟越过起步宽限后撞到机械限位
            limit_clear_ticks_ = 0;
        } else {
            drive_ticks_ = 0;
            if (limit_hit_ && ++limit_clear_ticks_ > 5) {
                limit_hit_ = false;
                limit_clear_ticks_ = 0;
            }
        }

        if (!std::isfinite(lv) || limit_hit_) {
            *lk_l_vel_ = *lk_r_vel_ = 0.0;
            *lk_l_tq_ = *lk_r_tq_ = limit_hit_ ? 1.5 : 0.0;
        } else {
            *lk_l_vel_ = *lk_r_vel_ = lv;
            *lk_l_tq_ = *lk_r_tq_ = 0.05;
        }

        ManualSnapshot snap{};
        snap.enabled = !bus_->force_disabled;
        snap.left = snap.right = rmcs_msgs::Switch::MIDDLE;
        *manual_snap_ = snap;
    }

private:
    static void simulate_belt(double direct_vel, double target, double& angle) {
        constexpr double kStepPerTick = 0.8;
        if (std::isfinite(direct_vel)) {
            angle += direct_vel * 0.0002;
        } else if (std::isfinite(target)) {
            angle += std::clamp(target - angle, -kStepPerTick, kStepPerTick);
        }
    }

    std::shared_ptr<SimBus> bus_;
    std::shared_ptr<SimHardwareCommand> command_partner_;

    OutputInterface<double> belt_l_angle_, belt_r_angle_;
    OutputInterface<bool> belt_stalled_;
    OutputInterface<double> lk_l_vel_, lk_r_vel_, lk_l_tq_, lk_r_tq_;
    OutputInterface<ManualSnapshot> manual_snap_;

    int drive_ticks_{0}, limit_clear_ticks_{0};
    bool limit_hit_{false};
};

class TestDriver final : public Component {
    class DriverCmd final : public Component {
    public:
        void update() override {}
    };

public:
    explicit TestDriver(std::shared_ptr<SimBus> bus)
        : bus_(std::move(bus))
        , cmd_partner_(create_partner_component<DriverCmd>(get_component_name() + "_command"))
        , belt_(*this, *cmd_partner_, "/dart/belt_action")
        , carriage_(*this, *cmd_partner_, "/dart/carriage_action")
        , filling_(*this, *cmd_partner_, "/dart/filling_action")
        , chassis_(*this, *cmd_partner_, "/dart/chassis_action")
        , trigger_(*cmd_partner_, "/dart/trigger_servo") {
        register_input("/dart/belt/left_motor/target_angle", l_tgt_, false);
        register_input("/dart/belt/left_motor/direct_velocity", l_dir_, false);
        register_input("/dart/trigger_servo/cmd_value", trig_cmd_, false);
        register_input("/dart/filling_servo/value", servo_val_, false);
        register_input("/dart/filling_lift/left_motor/control_velocity", lk_cv_, false);

        settings_.dart_count = 4;
        settings_.belt_trigger_distance = 50.5;
        settings_.belt_bottom_angle = -56.0;
        settings_.belt_above_lk_angle = -20.0;
        settings_.filling_enabled = true;
        settings_.filling_slide_delay_ticks = 30;
        settings_.trigger_lock_settle_ticks = 10;
        settings_.trigger_fire_settle_ticks = 12;
        settings_.action_timeout_ticks = 10000;
        settings_.home_timeout_ticks = 10000;
    }

    void before_updating() override {
        belt_.bind_optional(rclcpp::get_logger("test"));
        carriage_.bind_optional(rclcpp::get_logger("test"));
        filling_.bind_optional(rclcpp::get_logger("test"));
        chassis_.bind_optional(rclcpp::get_logger("test"));
        bind_or(l_tgt_, kNan);
        bind_or(l_dir_, kNan);
        bind_or(trig_cmd_, 1.0);
        bind_or(servo_val_, 1.0);
        bind_or(lk_cv_, 0.0);
    }

    void update() override {
        if (++tick_ > 200000)
            check(false, "global watchdog timeout");

        switch (stage_) {
        case 0: {
            if (!current_) {
                current_ = std::make_shared<BeltGotoAction>("goto_before_calib", belt_, -10.0, 2000);
                first_ = true;
            }
            if (run_until_done(false)) {
                current_.reset();
                stage_ = 1;
            }
            break;
        }
        case 1: {
            if (!current_) {
                current_ = std::make_shared<BeltCommandAction>(
                    "belt_calib", belt_, rmcs_dart_guidance::msg::BeltActionType::CALIBRATE, 2000);
                first_ = true;
            }
            if (run_until_done(true)) {
                zero_l_ = 12.3;
                zero_r_ = -5.7;
                current_.reset();
                stage_ = 2;
            }
            break;
        }
        case 2: {
            if (!current_) {
                current_ = std::make_shared<BeltGotoAction>("goto_rel_minus40", belt_, -40.0, 4000);
                first_ = true;
                post_hold_ = 0;
            }
            const auto st = first_ ? current_->tick_first() : current_->tick();
            first_ = false;
            check(st != ActionStatus::FAILURE, "GOTO(-40) failed");
            if (current_->elapsed_ticks() >= 5)
                check_goto(-40.0);
            if (st == ActionStatus::RUNNING)
                return;
            current_->finish_success();
            if (post_hold_ < 30) {
                check_goto(-40.0); // 成功后继续保持位置目标
                ++post_hold_;
                return;
            }
            current_.reset();
            stage_ = 3;
            break;
        }
        case 3: {
            if (!current_) {
                current_ = std::make_shared<BeltGotoAction>("goto_zero", belt_, 0.0, 4000);
                first_ = true;
            }
            if (run_until_done(true)) {
                current_.reset();
                stage_ = 4;
            }
            break;
        }
        case 4: {
            if (!current_) {
                runtime_state_.fire_count = 0;
                cstep_ = 0;
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-cycle", belt_, carriage_, filling_, chassis_, trigger_, runtime_state_,
                    settings_);
                check(current_ != nullptr, "make_task dart-cycle null");
                first_ = true;
            }
            observe_cycle();
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 1, "cycle fire_count != 1");
                check(cstep_ == 8 && fire_seen_, "cycle milestones incomplete");
                current_.reset();
                stage_ = 5;
            }
            break;
        }
        case 5: {
            if (!current_) {
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-launch-prepare", belt_, carriage_, filling_, chassis_, trigger_,
                    runtime_state_, settings_);
                check(current_ != nullptr, "make_task prepare null");
                first_ = true;
            }
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 1, "prepare changed fire_count");
                check(*trig_cmd_ > 0.5, "trigger not locked after prepare");
                current_.reset();
                stage_ = 6;
            }
            break;
        }
        case 6: {
            if (!current_) {
                current_ = rmcs_dart_guidance::v2::make_task(
                    "dart-fire", belt_, carriage_, filling_, chassis_, trigger_, runtime_state_,
                    settings_);
                check(current_ != nullptr, "make_task fire null");
                first_ = true;
            }
            if (run_until_done(true)) {
                check(runtime_state_.fire_count == 2, "split fire_count != 2");
                check(*trig_cmd_ < 0.5, "trigger not free after fire");
                current_.reset();
                stage_ = 7;
                stage_ticks_ = 0;
            }
            break;
        }
        case 7: {
            bus_->force_disabled = true;
            ++stage_ticks_;
            if (stage_ticks_ >= 5) {
                check(std::isnan(*lk_cv_), "disabled LK velocity must be NaN");
                check(*servo_val_ > 0.5, "disabled servo must return to block");
            }
            if (stage_ticks_ >= 30) {
                std::puts("new_dart_actions_test PASSED.");
                rclcpp::shutdown();
            }
            break;
        }
        }
    }

private:
    template <typename T, typename V>
    void bind_or(InputInterface<T>& iface, V&& v) {
        if (!iface.ready())
            iface.make_and_bind_directly(T(std::forward<V>(v)));
    }

    bool run_until_done(bool expect_ok) {
        const auto st = first_ ? current_->tick_first() : current_->tick();
        first_ = false;
        if (st == ActionStatus::RUNNING)
            return false;
        if (st == ActionStatus::SUCCESS) {
            check(expect_ok, "unexpected SUCCESS");
            current_->finish_success();
        } else {
            check(!expect_ok, "unexpected FAILURE");
            current_->finish_failure();
        }
        return true;
    }

    static bool near(double a, double b, double eps = 1e-6) { return std::abs(a - b) <= eps; }

    void check_goto(double rel) {
        check(near(*l_tgt_, zero_l_ + rel), "BeltGoto target_angle mismatch");
        check(std::isnan(*l_dir_), "BeltGoto must use planner position mode");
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
            if (*lk_cv_ < -0.1)
                cstep_ = 2;
            break;
        case 2:
            if (std::abs(*lk_cv_) < 0.05)
                lk_down_stopped_ = true;
            if (near(*l_tgt_, above_t)) {
                check(lk_down_stopped_, "belt lifted before LK reached bottom");
                cstep_ = 3;
            }
            break;
        case 3:
            if (*lk_cv_ > 0.1)
                lk_up_started_ = true;
            if (lk_up_started_ && std::abs(*lk_cv_) < 0.05)
                lk_up_stopped_ = true;
            if (*servo_val_ < 0.5) {
                check(lk_up_stopped_, "servo released before LK returned top");
                check(near(*l_tgt_, above_t), "belt drifted from above-LK target");
                servo_rel_tick_ = tick_;
                cstep_ = 4;
            }
            break;
        case 4:
            if (near(*l_tgt_, fire_t)) {
                check(tick_ - servo_rel_tick_ >=
                          static_cast<uint64_t>(settings_.filling_slide_delay_ticks),
                      "slide delay ignored");
                cstep_ = 5;
            }
            break;
        case 5:
            if (*trig_cmd_ > 0.5) {
                check(near(*l_tgt_, fire_t), "trigger locked while belt target wrong");
                cstep_ = 6;
            }
            break;
        case 6:
            if (near(*l_tgt_, zero_l_)) {
                check(*trig_cmd_ > 0.5, "trigger unlocked while belt returns zero");
                cstep_ = 7;
            }
            break;
        case 7:
            if (*trig_cmd_ < 0.5) {
                check(std::abs(bus_->left_angle - zero_l_) < 0.05,
                      "fired before belt reached software zero");
                fire_seen_ = true;
                cstep_ = 8;
            }
            break;
        default: break;
        }
    }

    static constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

    std::shared_ptr<SimBus> bus_;
    std::shared_ptr<DriverCmd> cmd_partner_;
    BeltActionResource belt_;
    CarriageActionResource carriage_;
    FillingActionResource filling_;
    ChassisActionResource chassis_;
    TriggerServoResource trigger_;

    InputInterface<double> l_tgt_, l_dir_, trig_cmd_, servo_val_, lk_cv_;

    NewDartSettings settings_;
    rmcs_dart_guidance::manager::ManagerRuntimeState runtime_state_;
    std::shared_ptr<manager::IAction> current_;
    bool first_{true};

    uint64_t tick_{0}, stage_ticks_{0}, post_hold_{0}, servo_rel_tick_{0};
    int stage_{0}, cstep_{0};
    double zero_l_{0.0}, zero_r_{0.0};
    bool lk_down_stopped_{false}, lk_up_started_{false}, lk_up_stopped_{false};
    bool fire_seen_{false};
};

std::shared_ptr<Component> load_plugin(
    pluginlib::ClassLoader<Component>& loader, const char* cls, const char* instance_name) {
    Component::initializing_component_name = instance_name;
    return loader.createSharedInstance(cls);
}

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor ros;

    {
        pluginlib::ClassLoader<Component> loader("rmcs_executor", "rmcs_executor::Component");

        rmcs_executor::Executor executor("dart_action_test", ros);

        Component::initializing_component_name = "sim_hardware";
        auto sim_hardware = std::make_shared<SimHardware>();
        executor.add_component(sim_hardware);

        executor.add_component(load_plugin(
            loader, "rmcs_core::controller::dart::FillingNewController", "filling_controller"));
        executor.add_component(load_plugin(
            loader, "rmcs_dart_guidance::v2::FillingActionComponent", "filling_action"));
        executor.add_component(load_plugin(
            loader, "rmcs_dart_guidance::v2::BeltActionComponent", "belt_action"));

        Component::initializing_component_name = "driver";
        auto driver = std::make_shared<TestDriver>(sim_hardware->bus());
        executor.add_component(driver);

        executor.start();
        while (rclcpp::ok())
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return 0;
}
