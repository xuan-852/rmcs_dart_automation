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
    // dart-init 归零后弹舱停靠位（相对软件零点的原始编码器 counts，正=离开微动开关方向）
    // 换算：1° ≈ 432.4 counts（8192 × 19 / 360）。由 yaml 参数 dart_init_carriage_park_rel 提供
    int64_t init_carriage_park_rel{0};

    bool configured() const {
        return dart_count > 0 && dart_count <= kMaxSlots && belt_trigger_distance > 0.0;
    }
};

inline std::shared_ptr<manager::Task> make_task(
    const std::string& cmd, BeltActionResource& belt, CarriageActionResource& carriage,
    ChassisActionResource& chassis, TriggerServoResource& trigger,
    manager::ManagerRuntimeState& runtime_state, const NewDartSettings& settings) {
    (void)chassis;
    (void)trigger;
    (void)runtime_state;

    using BeltType = rmcs_dart_guidance::msg::BeltActionType;
    using BeltAction = SeqCommandAction<BeltActionResource, BeltType>;
    using CarriageType = rmcs_dart_guidance::msg::CarriageActionType;
    using CarriageAction = SeqCommandAction<CarriageActionResource, CarriageType, int64_t>;

    // 超时 tick（1kHz 执行器 → 1 tick = 1ms），写死
    constexpr uint64_t kHomeTimeoutTicks = 500000;
    constexpr uint64_t kMechanismTimeoutTicks = 300000;
    constexpr uint64_t kCalibrateTimeoutTicks = 1000;

    // ── 归零/初始化：同步带 + 弹舱全链路 ──────────────────────────────────
    // belt HOME_TO_STALL → belt CALIBRATE → carriage HOME → carriage CALIBRATE
    //   → carriage GOTO(停靠位，离开微动开关)
    if (cmd == "dart-init") {
        auto task = std::make_shared<manager::Task>("dart-init", "初始化");
        task->then(std::make_shared<BeltAction>(
            "belt_home", belt, BeltType::HOME_TO_STALL, kHomeTimeoutTicks));
        task->then(std::make_shared<BeltAction>(
            "belt_calibrate", belt, BeltType::CALIBRATE, kCalibrateTimeoutTicks));
        task->then(std::make_shared<CarriageAction>(
            "carriage_home", carriage, CarriageType::HOME, kHomeTimeoutTicks));
        task->then(std::make_shared<CarriageAction>(
            "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeoutTicks));
        task->then(std::make_shared<CarriageAction>(
            "carriage_park_off_switch", carriage, CarriageType::GOTO, kMechanismTimeoutTicks,
            settings.init_carriage_park_rel));
        return task;
    }

    // ── 同步带两段控制 ───────────────────────────────────────────────────
    // down：从顶位低速拉到扳机位（PULL_TO_TRIGGER：先低速接近再 V 型梯形）
    if (cmd == "dart-belt-down") {
        auto task = std::make_shared<manager::Task>("dart-belt-down", "同步带下拉到扳机位");
        task->then(std::make_shared<BeltAction>(
            "belt_down_to_trigger", belt, BeltType::PULL_TO_TRIGGER, kMechanismTimeoutTicks,
            -std::abs(settings.belt_trigger_distance)));
        return task;
    }

    // up：推到底部停转（RETURN_TO_STALL：推到堵转即顶位，自校正，无需距离）
    if (cmd == "dart-belt-up") {
        auto task = std::make_shared<manager::Task>("dart-belt-up", "同步带推回顶位");
        task->then(std::make_shared<BeltAction>(
            "belt_up_to_stall", belt, BeltType::RETURN_TO_STALL, kMechanismTimeoutTicks));
        return task;
    }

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
        auto task = std::make_shared<manager::Task>(cmd, "弹舱定点闭环");
        task->then(std::make_shared<CarriageAction>(
            "carriage_goto", carriage, CarriageType::GOTO, kMechanismTimeoutTicks,
            target_encoder));
        return task;
    }

    return nullptr;
}

} // namespace rmcs_dart_guidance::v2
