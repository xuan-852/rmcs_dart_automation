#pragma once

#include "manager/runtime/action.hpp"
#include "manager/runtime/manager_types.hpp"
#include "manager/runtime/task.hpp"

#include <rmcs_dart_guidance/action/configuration_guard_action.hpp>
#include <rmcs_dart_guidance/action/delay_action.hpp>
#include <rmcs_dart_guidance/action/fire_count_increment_action.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <utility>

#include <rclcpp/logging.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_dart_guidance::v2 {

inline manager::ActionStatus check_action_feedback(
    const rmcs_dart_guidance::msg::ActionFeedback& fb, uint32_t req_seq) {
    using MechStatus = rmcs_dart_guidance::msg::MechanismStatus;
    if (fb.ack_seq != req_seq)
        return manager::ActionStatus::RUNNING;
    if (fb.status == MechStatus::SUCCEEDED)
        return manager::ActionStatus::SUCCESS;
    if (fb.status == MechStatus::FAILED || fb.status == MechStatus::ABORTED)
        return manager::ActionStatus::FAILURE;
    return manager::ActionStatus::RUNNING;
}

// ═════════════════════════════════════════════════════════════════════════════
// 1. 新镖架转接资源（对接 BeltActionComponent / CarriageActionComponent）
// ═════════════════════════════════════════════════════════════════════════════

class BeltActionResource {
    using Cmd = rmcs_dart_guidance::msg::BeltActionCommand;
    using Type = rmcs_dart_guidance::msg::BeltActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;

public:
    BeltActionResource(
        rmcs_executor::Component& status_comp, rmcs_executor::Component& cmd_comp,
        const std::string& prefix = "/dart/belt_action") {
        cmd_comp.register_output(prefix + "/command", command_, Cmd{});
        status_comp.register_input(prefix + "/feedback", feedback_, false);
    }

    BeltActionResource(const BeltActionResource&) = delete;
    BeltActionResource& operator=(const BeltActionResource&) = delete;

    void bind_optional(const rclcpp::Logger& logger) {
        if (!feedback_.ready()) {
            feedback_.make_and_bind_directly(Feedback{});
            RCLCPP_WARN(logger, "Failed to fetch \"/dart/belt_action/feedback\". Set to IDLE.");
        }
    }

    uint32_t request(Type type, double distance = 0.0) {
        *command_ = Cmd{++seq_, type, distance, 0.0, 0.0};
        return seq_;
    }

    // 故障/中止：同步带原地零速刹住（避免半途卸载导致皮筋回弹；双下急停由硬件层 NaN 断电）
    void safe_stop() { request(Type::HOLD); }

    manager::ActionStatus check(uint32_t req_seq) const {
        return check_action_feedback(*feedback_, req_seq);
    }

private:
    uint32_t seq_{0};
    rmcs_executor::Component::OutputInterface<Cmd> command_;
    rmcs_executor::Component::InputInterface<Feedback> feedback_;
};

class CarriageActionResource {
    using Cmd = rmcs_dart_guidance::msg::CarriageActionCommand;
    using Type = rmcs_dart_guidance::msg::CarriageActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;

public:
    CarriageActionResource(
        rmcs_executor::Component& status_comp, rmcs_executor::Component& cmd_comp,
        const std::string& prefix = "/dart/carriage_action") {
        cmd_comp.register_output(prefix + "/command", command_, Cmd{});
        status_comp.register_input(prefix + "/feedback", feedback_, false);
    }

    CarriageActionResource(const CarriageActionResource&) = delete;
    CarriageActionResource& operator=(const CarriageActionResource&) = delete;

    void bind_optional(const rclcpp::Logger& logger) {
        if (!feedback_.ready()) {
            feedback_.make_and_bind_directly(Feedback{});
            RCLCPP_WARN(
                logger, "Failed to fetch \"/dart/carriage_action/feedback\". Set to IDLE.");
        }
    }

    uint32_t request(Type type, int64_t target_encoder = 0) {
        *command_ = Cmd{++seq_, type, target_encoder};
        return seq_;
    }

    // 故障/急停：旋转货仓保持零速停在当前角度
    void safe_stop() { request(Type::HOLD); }

    manager::ActionStatus check(uint32_t req_seq) const {
        return check_action_feedback(*feedback_, req_seq);
    }

private:
    uint32_t seq_{0};
    rmcs_executor::Component::OutputInterface<Cmd> command_;
    rmcs_executor::Component::InputInterface<Feedback> feedback_;
};

class ChassisActionResource {
    using Cmd = rmcs_dart_guidance::msg::ChassisActionCommand;
    using Type = rmcs_dart_guidance::msg::ChassisActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;

public:
    ChassisActionResource(
        rmcs_executor::Component& status_comp, rmcs_executor::Component& cmd_comp,
        const std::string& prefix = "/dart/chassis_action") {
        cmd_comp.register_output(prefix + "/command", command_, Cmd{});
        status_comp.register_input(prefix + "/feedback", feedback_, false);
    }

    ChassisActionResource(const ChassisActionResource&) = delete;
    ChassisActionResource& operator=(const ChassisActionResource&) = delete;

    void bind_optional(const rclcpp::Logger& logger) {
        if (!feedback_.ready()) {
            feedback_.make_and_bind_directly(Feedback{});
            RCLCPP_WARN(
                logger, "Failed to fetch \"/dart/chassis_action/feedback\". Set to IDLE.");
        }
    }

    uint32_t request(Type type, double unused = 0.0) {
        (void)unused;
        *command_ = Cmd{++seq_, type};
        return seq_;
    }

    void safe_stop() { request(Type::HOLD); }

    manager::ActionStatus check(uint32_t req_seq) const {
        return check_action_feedback(*feedback_, req_seq);
    }

private:
    uint32_t seq_{0};
    rmcs_executor::Component::OutputInterface<Cmd> command_;
    rmcs_executor::Component::InputInterface<Feedback> feedback_;
};

// 扳机舵机控制资源（0.0=释放/发射，1.0=锁住；脉宽由 hardware 参数决定）
class TriggerServoResource {
public:
    explicit TriggerServoResource(
        rmcs_executor::Component& cmd_comp, const std::string& prefix = "/dart/trigger_servo") {
        cmd_comp.register_output(prefix + "/cmd_value", cmd_value_, 1.0);
    }

    TriggerServoResource(const TriggerServoResource&) = delete;
    TriggerServoResource& operator=(const TriggerServoResource&) = delete;

    void set_free() { *cmd_value_ = 0.0; }
    void set_lock() { *cmd_value_ = 1.0; }

private:
    rmcs_executor::Component::OutputInterface<double> cmd_value_;
};

class TriggerServoAction final : public manager::IAction {
public:
    TriggerServoAction(
        std::string name, TriggerServoResource& trigger, bool lock, uint64_t settle_ticks)
        : IAction(std::move(name))
        , trigger_(trigger)
        , lock_(lock)
        , settle_ticks_(settle_ticks) {}

    void on_enter() override {
        if (lock_)
            trigger_.set_lock();
        else
            trigger_.set_free();
    }

    manager::ActionStatus update() override {
        return elapsed_ticks() >= settle_ticks_ ? manager::ActionStatus::SUCCESS
                                                : manager::ActionStatus::RUNNING;
    }

private:
    TriggerServoResource& trigger_;
    bool lock_;
    uint64_t settle_ticks_;
};

// ═════════════════════════════════════════════════════════════════════════════
// 2. 通用带序号发令 Action（对标 action/mechanism_command_action.hpp）
// ═════════════════════════════════════════════════════════════════════════════

template <typename Resource, typename CommandType, typename ParamT = double>
class SeqCommandAction final : public manager::IAction {
public:
    SeqCommandAction(
        std::string name, Resource& resource, CommandType cmd, uint64_t timeout_ticks,
        ParamT param = ParamT{})
        : IAction(std::move(name))
        , resource_(resource)
        , cmd_(cmd)
        , timeout_ticks_(timeout_ticks)
        , param_(param) {}

    void on_enter() override { req_seq_ = resource_.request(cmd_, param_); }

    manager::ActionStatus update() override {
        const auto status = resource_.check(req_seq_);
        if (status == manager::ActionStatus::SUCCESS)
            return manager::ActionStatus::SUCCESS;
        if (status == manager::ActionStatus::FAILURE)
            return fail(manager::ActionFailureReason::DEPENDENCY_FAILURE);
        if (timeout_ticks_ > 0 && elapsed_ticks() >= timeout_ticks_)
            return fail(manager::ActionFailureReason::TIMEOUT);
        return manager::ActionStatus::RUNNING;
    }

    void on_failure() override { resource_.safe_stop(); }

    void on_cancel(manager::ActionCancelReason reason) override {
        if (reason != manager::ActionCancelReason::NORMAL_COMPLETION)
            resource_.safe_stop();
    }

private:
    Resource& resource_;
    CommandType cmd_;
    uint64_t timeout_ticks_;
    ParamT param_;
    uint32_t req_seq_{0};
};

// ═════════════════════════════════════════════════════════════════════════════
// 3. 任务剧本与构建工厂（复用老镖架 manager::Task / Delay / Guard / FireCount）
// ═════════════════════════════════════════════════════════════════════════════

struct NewDartSettings {
    static constexpr int kMaxSlots = 8;

    int dart_count{0};
    std::array<int64_t, kMaxSlots> staypoints{};
    double belt_trigger_distance{0.0};

    bool configured() const {
        return dart_count > 0 && dart_count <= kMaxSlots && belt_trigger_distance > 0.0;
    }
};

inline std::shared_ptr<manager::Task> make_task(
    const std::string& cmd, BeltActionResource& belt, CarriageActionResource& carriage,
    ChassisActionResource& chassis, TriggerServoResource& trigger,
    manager::ManagerRuntimeState& runtime_state, const NewDartSettings& settings) {
    (void)belt;
    (void)chassis;
    (void)trigger;
    (void)runtime_state;
    (void)settings;

    using CarriageType = rmcs_dart_guidance::msg::CarriageActionType;
    using CarriageAction = SeqCommandAction<CarriageActionResource, CarriageType, int64_t>;

    constexpr uint64_t kHomeTimeoutTicks = 500000;
    constexpr uint64_t kMechanismTimeoutTicks = 300000;
    constexpr uint64_t kCalibrateTimeoutTicks = 1000;

    // 单独调试 carriage 阶段暂时注释其余任务；恢复时取消注释即可
    // using BeltType = rmcs_dart_guidance::msg::BeltActionType;
    // using ChassisType = rmcs_dart_guidance::msg::ChassisActionType;
    // using BeltAction = SeqCommandAction<BeltActionResource, BeltType>;
    // using ChassisAction = SeqCommandAction<ChassisActionResource, ChassisType>;

    // constexpr uint64_t kServoSettleTicks = 300;
    // constexpr uint64_t kFireSettleTicks = 500;
    // constexpr uint64_t kChassisZeroTimeoutTicks = 20000;
    // constexpr uint64_t kChassisLevelTimeoutTicks = 60000;

    // //后面会重写一遍，现在看起来很乱是正常的
    // if (cmd == "dart-init") {
    //     auto task = std::make_shared<manager::Task>("dart-init", "初始化");
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_home", belt, BeltType::HOME_TO_STALL, kHomeTimeoutTicks));
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_calibrate", belt, BeltType::CALIBRATE, kCalibrateTimeoutTicks));
    //     // 弹舱机械暂未接线，测试同步带期间跳过 carriage_home / carriage_calibrate
    //     // task->then(std::make_shared<CarriageAction>(
    //     //     "carriage_home", carriage, CarriageType::HOME, kHomeTimeoutTicks));
    //     // task->then(std::make_shared<CarriageAction>(
    //     //     "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeoutTicks));
    //     task->then(std::make_shared<TriggerServoAction>(
    //         "trigger_free", trigger, /*lock=*/false, kServoSettleTicks));
    //     return task;
    // }

    // if (cmd == "dart-launch-prepare") {
    //     auto task = std::make_shared<manager::Task>("dart-launch-prepare", "发射准备");
    //     const int idx = static_cast<int>(runtime_state.fire_count);
    //     const bool slot_ok = settings.configured() && idx >= 0 && idx < settings.dart_count;
    //     // 弹舱机械暂未接线，测试同步带期间跳过 carriage_goto_current
    //     // const int64_t target_encoder =
    //     //     slot_ok ? settings.staypoints[static_cast<std::size_t>(idx)] : int64_t{0};

    //     task->then(std::make_shared<manager::ConfigurationGuardAction>(
    //         "settings_and_slot_configured", slot_ok));
    //     // task->then(std::make_shared<CarriageAction>(
    //     //     "carriage_goto_current", carriage, CarriageType::GOTO, kMechanismTimeoutTicks,
    //     //     target_encoder));
    //     task->then(std::make_shared<TriggerServoAction>(
    //         "trigger_free", trigger, /*lock=*/false, kServoSettleTicks));
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_down_to_trigger", belt, BeltType::PULL_TO_TRIGGER, kMechanismTimeoutTicks,
    //         -std::abs(settings.belt_trigger_distance)));
    //     task->then(std::make_shared<manager::DelayAction>("settle_delay", 200));
    //     task->then(std::make_shared<TriggerServoAction>(
    //         "trigger_lock", trigger, /*lock=*/true, kServoSettleTicks));
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_up_to_top", belt, BeltType::RETURN_TO_STALL, kMechanismTimeoutTicks));
    //     return task;
    // }

    // if (cmd == "dart-fire") {
    //     auto task = std::make_shared<manager::Task>("dart-fire", "发射");
    //     const bool can_fire = settings.dart_count <= 0
    //                        || static_cast<int>(runtime_state.fire_count) < settings.dart_count;

    //     task->then(std::make_shared<manager::ConfigurationGuardAction>("darts_remaining", can_fire));
    //     task->then(std::make_shared<TriggerServoAction>(
    //         "trigger_free", trigger, /*lock=*/false, kFireSettleTicks));
    //     task->then(std::make_shared<manager::FireCountIncrementAction>(
    //         "fire_count_increment", runtime_state.fire_count));
    //     return task;
    // }

    // if (cmd == "dart-launch-cancel") {
    //     auto task = std::make_shared<manager::Task>("dart-launch-cancel", "取消发射");
    //     // 对齐老镖架：先回到已知起点并下拉接住滑块，再释放扳机由同步带送回顶
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_ensure_top", belt, BeltType::RETURN_TO_STALL, kMechanismTimeoutTicks));
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_down_to_catch", belt, BeltType::PULL_TO_TRIGGER, kMechanismTimeoutTicks,
    //         -std::abs(settings.belt_trigger_distance)));
    //     task->then(std::make_shared<manager::DelayAction>("settle_delay", 200));
    //     task->then(std::make_shared<TriggerServoAction>(
    //         "trigger_free", trigger, /*lock=*/false, kServoSettleTicks));
    //     task->then(std::make_shared<BeltAction>(
    //         "belt_up_to_top", belt, BeltType::RETURN_TO_STALL, kMechanismTimeoutTicks));
    //     return task;
    // }

    // if (cmd == "dart-chassis-zero-calibrate") {
    //     auto task = std::make_shared<manager::Task>("dart-chassis-zero-calibrate", "底盘4z寻底标零");
    //     task->then(std::make_shared<ChassisAction>(
    //         "chassis_zero_calibrate", chassis, ChassisType::ZERO_CALIBRATE,
    //         kChassisZeroTimeoutTicks));
    //     return task;
    // }

    // if (cmd == "dart-chassis-level") {
    //     auto task = std::make_shared<manager::Task>("dart-chassis-level", "底盘4z寻底并调平");
    //     task->then(std::make_shared<ChassisAction>(
    //         "chassis_zero_calibrate", chassis, ChassisType::ZERO_CALIBRATE,
    //         kChassisZeroTimeoutTicks));
    //     task->then(std::make_shared<ChassisAction>(
    //         "chassis_level", chassis, ChassisType::LEVEL, kChassisLevelTimeoutTicks));
    //     return task;
    // }

    if (cmd == "dart-carriage-home") {
        auto task = std::make_shared<manager::Task>("dart-carriage-home", "弹舱单独归零");
        task->then(std::make_shared<CarriageAction>(
            "carriage_home", carriage, CarriageType::HOME, kHomeTimeoutTicks));
        task->then(std::make_shared<CarriageAction>(
            "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeoutTicks));
        return task;
    }

    constexpr std::string_view kCarriageGotoPrefix = "dart-carriage-goto:";
    if (cmd.starts_with(kCarriageGotoPrefix)) {
        int64_t target_encoder = 0;
        const std::string_view arg{cmd.data() + kCarriageGotoPrefix.size(),
                                   cmd.size() - kCarriageGotoPrefix.size()};
        const auto [ptr, ec] = std::from_chars(arg.data(), arg.data() + arg.size(), target_encoder);
        if (ec != std::errc{} || ptr != arg.data() + arg.size())
            return nullptr;
        auto task = std::make_shared<manager::Task>(cmd, "弹舱定点闭环测试");
        task->then(std::make_shared<CarriageAction>(
            "carriage_goto_test", carriage, CarriageType::GOTO, kMechanismTimeoutTicks,
            target_encoder));
        return task;
    }

    return nullptr;
}

} // namespace rmcs_dart_guidance::v2
