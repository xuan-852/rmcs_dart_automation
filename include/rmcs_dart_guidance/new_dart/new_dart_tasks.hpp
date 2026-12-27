#pragma once

#include "manager/runtime/action.hpp"
#include "manager/runtime/manager_types.hpp"
#include "manager/runtime/task.hpp"

#include <rmcs_dart_guidance/action/configuration_guard_action.hpp>
#include <rmcs_dart_guidance/action/delay_action.hpp>
#include <rmcs_dart_guidance/action/fire_count_increment_action.hpp>
#include <rmcs_dart_guidance/msg/new_dart_action.hpp>

#include <algorithm>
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
// 1. 新镖架转接资源（对接各原子动作执行组件）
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

    // 故障/中止：同步带原地零速刹住（双下急停由硬件层 NaN 断电）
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

    void safe_stop() { request(Type::HOLD); }

    manager::ActionStatus check(uint32_t req_seq) const {
        return check_action_feedback(*feedback_, req_seq);
    }

private:
    uint32_t seq_{0};
    rmcs_executor::Component::OutputInterface<Cmd> command_;
    rmcs_executor::Component::InputInterface<Feedback> feedback_;
};

class FillingActionResource {
    using Cmd = rmcs_dart_guidance::msg::FillingActionCommand;
    using Type = rmcs_dart_guidance::msg::FillingActionType;
    using Feedback = rmcs_dart_guidance::msg::ActionFeedback;

public:
    FillingActionResource(
        rmcs_executor::Component& status_comp, rmcs_executor::Component& cmd_comp,
        const std::string& prefix = "/dart/filling_action") {
        cmd_comp.register_output(prefix + "/command", command_, Cmd{});
        status_comp.register_input(prefix + "/feedback", feedback_, false);
    }

    FillingActionResource(const FillingActionResource&) = delete;
    FillingActionResource& operator=(const FillingActionResource&) = delete;

    void bind_optional(const rclcpp::Logger& logger) {
        if (!feedback_.ready()) {
            feedback_.make_and_bind_directly(Feedback{});
            RCLCPP_WARN(logger, "Failed to fetch \"/dart/filling_action/feedback\". Set to IDLE.");
        }
    }

    uint32_t request(Type type, double param = 0.0) {
        *command_ = Cmd{++seq_, type, param};
        return seq_;
    }

    // 故障/急停：LK 停住、挡镖舵机回挡镖位防掉镖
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

// 扳机舵机控制资源（0.0=触发释放，1.0=扣上锁住；脉宽由硬件参数决定）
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
// 2. 通用带序号发令 Action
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
// 3. 任务剧本与构建工厂
// ═════════════════════════════════════════════════════════════════════════════

struct NewDartSettings {
    static constexpr int kMaxSlots = 8;

    int dart_count{4};
    std::array<int64_t, kMaxSlots> staypoints{};
    double belt_trigger_distance{50.5};
    // Belt 软件零点：HOME_TO_STALL 后执行 CALIBRATE 时的左右编码器角度。
    // Belt GOTO 目标角均相对该软件零点（向下为负、向上为正），以下角度待实测填写：
    double belt_bottom_angle{-45.0};       // 第 1 步 Belt 最底承接位置（相对零点目标角 rad）
    double belt_above_lk_angle{-20.0};     // 第 2 步 Belt 带镖超过 LK 装填区的目标角（rad）
    bool filling_enabled{true};
    uint64_t home_timeout_ticks{60000};    // 归零类超时 tick（默认 60s）
    uint64_t action_timeout_ticks{30000};  // 普通机构动作超时 tick（默认 30s）
    int64_t filling_slide_delay_ticks{800}; // 放平后新镖自然滑入预装填位的延时 tick（默认 0.8s）
    uint64_t trigger_lock_settle_ticks{300}; // 扳机扣上稳定 tick（默认 0.3s）
    uint64_t trigger_fire_settle_ticks{500}; // 扳机触发完成窗口 tick（默认 0.5s）
    int64_t init_carriage_park_rel{0};

    bool configured() const {
        return dart_count > 0 && dart_count <= kMaxSlots && std::isfinite(belt_trigger_distance)
            && belt_trigger_distance > 0.0 && std::isfinite(belt_bottom_angle)
            && std::isfinite(belt_above_lk_angle);
    }
};

using BeltSeqAction = SeqCommandAction<BeltActionResource, rmcs_dart_guidance::msg::BeltActionType>;
using FillingSeqAction =
    SeqCommandAction<FillingActionResource, rmcs_dart_guidance::msg::FillingActionType>;
using CarriageSeqAction =
    SeqCommandAction<CarriageActionResource, rmcs_dart_guidance::msg::CarriageActionType, int64_t>;

// 第 1~7 步：装填并把镖带到发射位 → 扳机扣上 → Belt 回软件零位（扳机保持扣上）
inline void append_load_and_lock_actions(
    const std::shared_ptr<manager::Task>& task, BeltActionResource& belt, FillingActionResource& filling,
    TriggerServoResource& trigger, const NewDartSettings& settings) {
    using BeltType = rmcs_dart_guidance::msg::BeltActionType;
    using FillingType = rmcs_dart_guidance::msg::FillingActionType;

    // 1. LK 从上顶点向下到下限位；Belt 已在最底承接位，挡镖舵机处于挡镖位防掉镖。
    //    保守先让 Belt 下行到最底并位置保持，再让 LK 下行；挡镖舵机先写挡镖位。
    if (settings.filling_enabled)
        task->then(std::make_shared<FillingSeqAction>(
            "filling_servo_block", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));

    task->then(std::make_shared<BeltSeqAction>(
        "belt_to_bottom_catch", belt, BeltType::GOTO, settings.action_timeout_ticks,
        settings.belt_bottom_angle));

    if (settings.filling_enabled)
        task->then(std::make_shared<FillingSeqAction>(
            "filling_lk_down_to_limit", filling, FillingType::DOWN_TO_LIMIT,
            settings.action_timeout_ticks));

    // 2. Belt 带飞镖向上超过 LK 装填区（角度待实测，Belt 成功后持续位置保持）
    task->then(std::make_shared<BeltSeqAction>(
        "belt_above_lk_loading", belt, BeltType::GOTO, settings.action_timeout_ticks,
        settings.belt_above_lk_angle));

    // 3. LK 向上回到顶点限位（期间 Belt 保持上一目标角不动）
    if (settings.filling_enabled)
        task->then(std::make_shared<FillingSeqAction>(
            "filling_lk_up_to_limit", filling, FillingType::UP_TO_LIMIT,
            settings.action_timeout_ticks));

    // 4. 挡镖舵机放平，下一支新镖靠重力自然滑入预装填位（第二支在扳机上方自然卡住排队）
    if (settings.filling_enabled) {
        task->then(std::make_shared<FillingSeqAction>(
            "filling_servo_release", filling, FillingType::SERVO_RELEASE,
            settings.action_timeout_ticks));
        task->then(std::make_shared<manager::DelayAction>(
            "filling_slide_delay", static_cast<uint64_t>(
                                       std::max<int64_t>(0, settings.filling_slide_delay_ticks))));
    }

    // 5. Belt 带当前这支镖下到发射位置（复用已有 belt_trigger_distance，向零点下方目标角走）
    task->then(std::make_shared<BeltSeqAction>(
        "belt_to_fire_position", belt, BeltType::GOTO, settings.action_timeout_ticks,
        -std::abs(settings.belt_trigger_distance)));

    // 6. 扳机扣上
    task->then(std::make_shared<TriggerServoAction>(
        "trigger_lock", trigger, true, settings.trigger_lock_settle_ticks));

    // 7. Belt 回软件零位让开（扳机保持扣上）
    task->then(std::make_shared<BeltSeqAction>(
        "belt_return_zero", belt, BeltType::GOTO, settings.action_timeout_ticks, 0.0));
}

inline void append_fire_actions(
    const std::shared_ptr<manager::Task>& task, TriggerServoResource& trigger, manager::ManagerRuntimeState& runtime_state,
    const NewDartSettings& settings) {
    task->then(std::make_shared<TriggerServoAction>(
        "trigger_fire", trigger, false, settings.trigger_fire_settle_ticks));
    task->then(std::make_shared<manager::FireCountIncrementAction>(
        "fire_count_increment", runtime_state.fire_count));
}

inline std::shared_ptr<manager::Task> make_task(
    const std::string& cmd, BeltActionResource& belt, CarriageActionResource& carriage,
    FillingActionResource& filling, ChassisActionResource& chassis, TriggerServoResource& trigger,
    manager::ManagerRuntimeState& runtime_state, const NewDartSettings& settings) {
    (void)chassis;

    using BeltType = rmcs_dart_guidance::msg::BeltActionType;
    using FillingType = rmcs_dart_guidance::msg::FillingActionType;
    using CarriageType = rmcs_dart_guidance::msg::CarriageActionType;

    constexpr uint64_t kCalibrateTimeoutTicks = 1000;

    if (cmd == "dart-init") {
        auto task = std::make_shared<manager::Task>("dart-init", "初始化");
        task->then(std::make_shared<BeltSeqAction>(
            "belt_home", belt, BeltType::HOME_TO_STALL, settings.home_timeout_ticks));
        task->then(std::make_shared<BeltSeqAction>(
            "belt_calibrate", belt, BeltType::CALIBRATE, kCalibrateTimeoutTicks));
        if (settings.filling_enabled) {
            task->then(std::make_shared<FillingSeqAction>(
                "filling_lk_init_up", filling, FillingType::UP_TO_LIMIT,
                settings.home_timeout_ticks));
            task->then(std::make_shared<FillingSeqAction>(
                "filling_servo_init_block", filling, FillingType::SERVO_BLOCK,
                settings.action_timeout_ticks));
        }
        task->then(std::make_shared<CarriageSeqAction>(
            "carriage_home", carriage, CarriageType::HOME, settings.home_timeout_ticks));
        task->then(std::make_shared<CarriageSeqAction>(
            "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeoutTicks));
        task->then(std::make_shared<CarriageSeqAction>(
            "carriage_park_off_switch", carriage, CarriageType::GOTO,
            settings.action_timeout_ticks, settings.init_carriage_park_rel));
        return task;
    }

    // ── 装填单步台架调试命令 ──
    if (cmd == "dart-lk-up" && settings.filling_enabled) {
        auto task = std::make_shared<manager::Task>(cmd, "LK 上行到上极限");
        task->then(std::make_shared<FillingSeqAction>(
            "lk_up", filling, FillingType::UP_TO_LIMIT, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-lk-down" && settings.filling_enabled) {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖后 LK 下行到下极限");
        task->then(std::make_shared<FillingSeqAction>(
            "block_before_down", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
        task->then(std::make_shared<FillingSeqAction>(
            "lk_down", filling, FillingType::DOWN_TO_LIMIT, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-filling-block") {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖舵机到挡镖位");
        task->then(std::make_shared<FillingSeqAction>(
            "servo_block", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-filling-release") {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖舵机到放平位");
        task->then(std::make_shared<FillingSeqAction>(
            "servo_release", filling, FillingType::SERVO_RELEASE, settings.action_timeout_ticks));
        return task;
    }

    // ── 装填→击发循环任务（步骤完全按机械给定顺序）──
    if (cmd == "dart-launch-prepare" || cmd == "dart-cycle") {
        const bool slot_ok = settings.configured()
                          && runtime_state.fire_count < static_cast<uint32_t>(settings.dart_count);
        auto task = std::make_shared<manager::Task>(
            cmd, cmd == "dart-cycle" ? "完整单发装填击发循环" : "装填准备至待击发");
        task->then(std::make_shared<manager::ConfigurationGuardAction>(
            "cycle_settings_and_slot_guard", slot_ok));
        append_load_and_lock_actions(task, belt, filling, trigger, settings);
        if (cmd == "dart-cycle")
            append_fire_actions(task, trigger, runtime_state, settings);
        return task;
    }

    if (cmd == "dart-fire") {
        const bool can_fire = settings.dart_count <= 0
                           || static_cast<int>(runtime_state.fire_count) < settings.dart_count;
        auto task = std::make_shared<manager::Task>(cmd, "扳机触发发射");
        task->then(std::make_shared<manager::ConfigurationGuardAction>(
            "darts_remaining", can_fire));
        append_fire_actions(task, trigger, runtime_state, settings);
        return task;
    }

    // ── 既有同步带与弹舱调试任务 ──
    if (cmd == "dart-belt-down") {
        auto task = std::make_shared<manager::Task>("dart-belt-down", "同步带下拉到扳机位");
        task->then(std::make_shared<BeltSeqAction>(
            "belt_down_to_trigger", belt, BeltType::PULL_TO_TRIGGER, settings.action_timeout_ticks,
            -std::abs(settings.belt_trigger_distance)));
        return task;
    }

    if (cmd == "dart-belt-up") {
        auto task = std::make_shared<manager::Task>("dart-belt-up", "同步带推回顶位");
        task->then(std::make_shared<BeltSeqAction>(
            "belt_up_to_stall", belt, BeltType::RETURN_TO_STALL, settings.action_timeout_ticks));
        return task;
    }

    if (cmd == "dart-carriage-home") {
        auto task = std::make_shared<manager::Task>("dart-carriage-home", "弹舱单独归零");
        task->then(std::make_shared<CarriageSeqAction>(
            "carriage_home", carriage, CarriageType::HOME, settings.home_timeout_ticks));
        task->then(std::make_shared<CarriageSeqAction>(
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
        task->then(std::make_shared<CarriageSeqAction>(
            "carriage_goto", carriage, CarriageType::GOTO, settings.action_timeout_ticks,
            target_encoder));
        return task;
    }

    return nullptr;
}

} // namespace rmcs_dart_guidance::v2
