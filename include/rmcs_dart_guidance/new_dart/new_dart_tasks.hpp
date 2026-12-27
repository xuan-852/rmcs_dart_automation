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
// 1. 动作组件命令/回执接口的资源封装（每个资源只包一组 command + feedback）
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
            RCLCPP_WARN(logger, "Failed to fetch belt action feedback. Set to IDLE.");
        }
    }

    uint32_t request(Type type, double distance = 0.0) {
        Cmd cmd{};
        cmd.seq = ++seq_;
        cmd.type = type;
        cmd.distance = distance;
        *command_ = cmd;
        return cmd.seq;
    }

    // GOTO：以顶部标定软件零点为基准的目标角度（rad，向下为负）
    uint32_t request_goto(double target_angle) {
        Cmd cmd{};
        cmd.seq = ++seq_;
        cmd.type = Type::GOTO;
        cmd.target_angle = target_angle;
        *command_ = cmd;
        return cmd.seq;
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
            RCLCPP_WARN(logger, "Failed to fetch carriage action feedback. Set to IDLE.");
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
            RCLCPP_WARN(logger, "Failed to fetch filling action feedback. Set to IDLE.");
        }
    }

    uint32_t request(Type type) {
        *command_ = Cmd{++seq_, type};
        return seq_;
    }

    // 故障安全停：LK 停住 + 挡镖舵机回挡镖位（对应明确的 SAFE_HOLD 动作）
    void safe_stop() { request(Type::SAFE_HOLD); }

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
            RCLCPP_WARN(logger, "Failed to fetch chassis action feedback. Set to IDLE.");
        }
    }

    uint32_t request(Type type) {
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

// 扳机舵机控制资源（0.0=触发释放，1.0=扣上锁止）
class TriggerServoResource {
public:
    explicit TriggerServoResource(
        rmcs_executor::Component& cmd_comp, const std::string& prefix = "/dart/trigger_servo") {
        cmd_comp.register_output(prefix + "/cmd_value", cmd_value_, 1.0);
    }

    void set_free() { *cmd_value_ = 0.0; }
    void set_lock() { *cmd_value_ = 1.0; }

private:
    rmcs_executor::Component::OutputInterface<double> cmd_value_;
};

// ═════════════════════════════════════════════════════════════════════════════
// 2. 任务用的显式动作单元（名字直接说明作用，参数含义不混用）
// ═════════════════════════════════════════════════════════════════════════════

// 带序号指令通用检查的小工具基类（统一处理回执、超时和失败/取消安全停）
class ActionWithTimeout : public manager::IAction {
public:
    ActionWithTimeout(std::string name, uint64_t timeout_ticks)
        : IAction(std::move(name))
        , timeout_ticks_(timeout_ticks) {}

    manager::ActionStatus update() override {
        const auto status = check_feedback();
        if (status == manager::ActionStatus::SUCCESS)
            return manager::ActionStatus::SUCCESS;
        if (status == manager::ActionStatus::FAILURE)
            return fail(manager::ActionFailureReason::DEPENDENCY_FAILURE);
        if (timeout_ticks_ > 0 && elapsed_ticks() >= timeout_ticks_)
            return fail(manager::ActionFailureReason::TIMEOUT);
        return manager::ActionStatus::RUNNING;
    }

    void on_failure() override { safe_stop(); }

    void on_cancel(manager::ActionCancelReason reason) override {
        if (reason != manager::ActionCancelReason::NORMAL_COMPLETION)
            safe_stop();
    }

private:
    virtual manager::ActionStatus check_feedback() const = 0;
    virtual void safe_stop() = 0;

    uint64_t timeout_ticks_;
};

class BeltCommandAction final : public ActionWithTimeout {
public:
    BeltCommandAction(
        std::string name, BeltActionResource& belt,
        rmcs_dart_guidance::msg::BeltActionType type, uint64_t timeout_ticks,
        double distance = 0.0)
        : ActionWithTimeout(std::move(name), timeout_ticks)
        , belt_(belt)
        , type_(type)
        , distance_(distance) {}

    void on_enter() override { req_seq_ = belt_.request(type_, distance_); }

private:
    manager::ActionStatus check_feedback() const override { return belt_.check(req_seq_); }
    void safe_stop() override { belt_.safe_stop(); }

    BeltActionResource& belt_;
    rmcs_dart_guidance::msg::BeltActionType type_;
    double distance_{0.0};
    uint32_t req_seq_{0};
};

// Belt 走到相对软件零点的目标角 target_angle（rad，向下为负）
class BeltGotoAction final : public ActionWithTimeout {
public:
    BeltGotoAction(
        std::string name, BeltActionResource& belt, double target_angle,
        uint64_t timeout_ticks)
        : ActionWithTimeout(std::move(name), timeout_ticks)
        , belt_(belt)
        , target_angle_(target_angle) {}

    void on_enter() override { req_seq_ = belt_.request_goto(target_angle_); }

private:
    manager::ActionStatus check_feedback() const override { return belt_.check(req_seq_); }
    void safe_stop() override { belt_.safe_stop(); }

    BeltActionResource& belt_;
    double target_angle_;
    uint32_t req_seq_{0};
};

class FillingCommandAction final : public ActionWithTimeout {
public:
    FillingCommandAction(
        std::string name, FillingActionResource& filling,
        rmcs_dart_guidance::msg::FillingActionType type, uint64_t timeout_ticks)
        : ActionWithTimeout(std::move(name), timeout_ticks)
        , filling_(filling)
        , type_(type) {}

    void on_enter() override { req_seq_ = filling_.request(type_); }

private:
    manager::ActionStatus check_feedback() const override { return filling_.check(req_seq_); }
    void safe_stop() override { filling_.safe_stop(); }

    FillingActionResource& filling_;
    rmcs_dart_guidance::msg::FillingActionType type_;
    uint32_t req_seq_{0};
};

class CarriageCommandAction final : public ActionWithTimeout {
public:
    CarriageCommandAction(
        std::string name, CarriageActionResource& carriage,
        rmcs_dart_guidance::msg::CarriageActionType type, uint64_t timeout_ticks,
        int64_t target_encoder = 0)
        : ActionWithTimeout(std::move(name), timeout_ticks)
        , carriage_(carriage)
        , type_(type)
        , target_encoder_(target_encoder) {}

    void on_enter() override { req_seq_ = carriage_.request(type_, target_encoder_); }

private:
    manager::ActionStatus check_feedback() const override { return carriage_.check(req_seq_); }
    void safe_stop() override { carriage_.safe_stop(); }

    CarriageActionResource& carriage_;
    rmcs_dart_guidance::msg::CarriageActionType type_;
    int64_t target_encoder_{0};
    uint32_t req_seq_{0};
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
// 3. 任务剧本参数与构建工厂
// ═════════════════════════════════════════════════════════════════════════════

struct NewDartSettings {
    static constexpr int kMaxSlots = 8;

    int dart_count{4};
    double belt_trigger_distance{50.5};   // 顶部软件零点到固定扳机/发射位置的距离（取正数）

    // Belt 目标角均相对顶部标定软件零点（向下为负、向上为正），以下为待实测参数：
    double belt_bottom_angle{-56.0};      // 第 1 步 Belt 最底承接位置目标角（rad，应低于发射位）
    double belt_above_lk_angle{-20.0};    // 第 2 步 Belt 带镖越过 LK 装填区的目标角（rad）

    bool filling_enabled{true};
    uint64_t home_timeout_ticks{60000};
    uint64_t action_timeout_ticks{30000};
    int64_t filling_slide_delay_ticks{800};
    uint64_t trigger_lock_settle_ticks{300};
    uint64_t trigger_fire_settle_ticks{500};
    int64_t init_carriage_park_rel{0};

    bool configured() const {
        return dart_count > 0 && dart_count <= kMaxSlots && std::isfinite(belt_trigger_distance)
            && belt_trigger_distance > 0.0 && std::isfinite(belt_bottom_angle)
            && std::isfinite(belt_above_lk_angle);
    }
};

namespace detail {

using BeltType = rmcs_dart_guidance::msg::BeltActionType;
using FillingType = rmcs_dart_guidance::msg::FillingActionType;
using CarriageType = rmcs_dart_guidance::msg::CarriageActionType;

// 第 1~7 步：装填并带到发射位置 → 扳机扣上 → Belt 回软件零位（扳机保持扣上）
inline void append_load_and_lock_steps(
    const std::shared_ptr<manager::Task>& task, BeltActionResource& belt,
    FillingActionResource& filling, TriggerServoResource& trigger,
    const NewDartSettings& settings) {
    // 第 1 步：挡镖舵机在挡镖位，Belt 先到最底承接位，然后 LK 从上顶点向下运行到下限位
    if (settings.filling_enabled)
        task->then(std::make_shared<FillingCommandAction>(
            "servo_block", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
    task->then(std::make_shared<BeltGotoAction>(
        "belt_to_bottom_catch", belt, settings.belt_bottom_angle, settings.action_timeout_ticks));
    if (settings.filling_enabled)
        task->then(std::make_shared<FillingCommandAction>(
            "lk_down_to_limit", filling, FillingType::DOWN_TO_LIMIT, settings.action_timeout_ticks));

    // 第 2 步：Belt 带飞镖向上运行，超过 LK 装填位置
    task->then(std::make_shared<BeltGotoAction>(
        "belt_above_lk_loading", belt, settings.belt_above_lk_angle, settings.action_timeout_ticks));

    // 第 3 步：LK 向上回到顶点限位（Belt 保持在超过 LK 装填区的目标角不动）
    if (settings.filling_enabled)
        task->then(std::make_shared<FillingCommandAction>(
            "lk_up_to_limit", filling, FillingType::UP_TO_LIMIT, settings.action_timeout_ticks));

    // 第 4 步：挡镖舵机放平，下一支新镖自然滑入预装填位（第二支在扳机上方自然卡住）
    if (settings.filling_enabled) {
        task->then(std::make_shared<FillingCommandAction>(
            "servo_release", filling, FillingType::SERVO_RELEASE, settings.action_timeout_ticks));
        task->then(std::make_shared<manager::DelayAction>(
            "slide_into_preload_delay",
            static_cast<uint64_t>(std::max<int64_t>(0, settings.filling_slide_delay_ticks))));
    }

    // 第 5 步：Belt 带当前这支镖下到发射位置（目标角 = -belt_trigger_distance）
    task->then(std::make_shared<BeltGotoAction>(
        "belt_to_fire_position", belt, -std::abs(settings.belt_trigger_distance),
        settings.action_timeout_ticks));

    // 第 6 步：扳机扣上
    task->then(std::make_shared<TriggerServoAction>(
        "trigger_lock", trigger, true, settings.trigger_lock_settle_ticks));

    // 第 7 步：Belt 回到软件零位（扳机保持扣上）
    task->then(std::make_shared<BeltGotoAction>(
        "belt_return_zero", belt, 0.0, settings.action_timeout_ticks));
}

// 第 8 步：扳机触发并在成功后递增发射计数
inline void append_fire_step(
    const std::shared_ptr<manager::Task>& task, TriggerServoResource& trigger,
    manager::ManagerRuntimeState& runtime_state, const NewDartSettings& settings) {
    task->then(std::make_shared<TriggerServoAction>(
        "trigger_fire", trigger, false, settings.trigger_fire_settle_ticks));
    task->then(std::make_shared<manager::FireCountIncrementAction>(
        "fire_count_increment", runtime_state.fire_count));
}

} // namespace detail

inline std::shared_ptr<manager::Task> make_task(
    const std::string& cmd, BeltActionResource& belt, CarriageActionResource& carriage,
    FillingActionResource& filling, ChassisActionResource& chassis, TriggerServoResource& trigger,
    manager::ManagerRuntimeState& runtime_state, const NewDartSettings& settings) {
    (void)chassis;
    using namespace detail;

    constexpr uint64_t kCalibrateTimeout = 1000;

    if (cmd == "dart-init") {
        auto task = std::make_shared<manager::Task>("dart-init", "初始化");
        task->then(std::make_shared<BeltCommandAction>(
            "belt_home", belt, BeltType::HOME_TO_STALL, settings.home_timeout_ticks));
        task->then(std::make_shared<BeltCommandAction>(
            "belt_calibrate", belt, BeltType::CALIBRATE, kCalibrateTimeout));
        if (settings.filling_enabled) {
            task->then(std::make_shared<FillingCommandAction>(
                "lk_init_up_to_top", filling, FillingType::UP_TO_LIMIT, settings.home_timeout_ticks));
            task->then(std::make_shared<FillingCommandAction>(
                "servo_init_block", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
        }
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_home", carriage, CarriageType::HOME, settings.home_timeout_ticks));
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeout));
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_park_off_switch", carriage, CarriageType::GOTO,
            settings.action_timeout_ticks, settings.init_carriage_park_rel));
        return task;
    }

    // 装填机构单步台架调试命令
    if (cmd == "dart-lk-up" && settings.filling_enabled) {
        auto task = std::make_shared<manager::Task>(cmd, "LK 上行到上极限");
        task->then(std::make_shared<FillingCommandAction>(
            "lk_up", filling, FillingType::UP_TO_LIMIT, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-lk-down" && settings.filling_enabled) {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖后 LK 下行到下极限");
        task->then(std::make_shared<FillingCommandAction>(
            "block_before_down", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
        task->then(std::make_shared<FillingCommandAction>(
            "lk_down", filling, FillingType::DOWN_TO_LIMIT, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-filling-block") {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖舵机到挡镖位");
        task->then(std::make_shared<FillingCommandAction>(
            "servo_block", filling, FillingType::SERVO_BLOCK, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-filling-release") {
        auto task = std::make_shared<manager::Task>(cmd, "挡镖舵机到放平位");
        task->then(std::make_shared<FillingCommandAction>(
            "servo_release", filling, FillingType::SERVO_RELEASE, settings.action_timeout_ticks));
        return task;
    }

    // 装填→击发任务
    if (cmd == "dart-launch-prepare" || cmd == "dart-cycle") {
        const bool slot_ok = settings.configured()
                          && runtime_state.fire_count < static_cast<uint32_t>(settings.dart_count);
        auto task = std::make_shared<manager::Task>(
            cmd, cmd == "dart-cycle" ? "完整单发装填击发循环" : "装填准备至待击发");
        task->then(std::make_shared<manager::ConfigurationGuardAction>(
            "cycle_settings_and_slot_guard", slot_ok));
        append_load_and_lock_steps(task, belt, filling, trigger, settings);
        if (cmd == "dart-cycle")
            append_fire_step(task, trigger, runtime_state, settings);
        return task;
    }

    if (cmd == "dart-fire") {
        const bool can_fire = static_cast<int>(runtime_state.fire_count) < settings.dart_count;
        auto task = std::make_shared<manager::Task>(cmd, "扳机触发发射");
        task->then(std::make_shared<manager::ConfigurationGuardAction>("darts_remaining", can_fire));
        append_fire_step(task, trigger, runtime_state, settings);
        return task;
    }

    // 既有台架调试命令
    if (cmd == "dart-belt-down") {
        auto task = std::make_shared<manager::Task>(cmd, "同步带下拉到扳机位");
        task->then(std::make_shared<BeltCommandAction>(
            "belt_down_to_trigger", belt, BeltType::PULL_TO_TRIGGER, settings.action_timeout_ticks,
            -std::abs(settings.belt_trigger_distance)));
        return task;
    }
    if (cmd == "dart-belt-up") {
        auto task = std::make_shared<manager::Task>(cmd, "同步带推回顶位");
        task->then(std::make_shared<BeltCommandAction>(
            "belt_up_to_stall", belt, BeltType::RETURN_TO_STALL, settings.action_timeout_ticks));
        return task;
    }
    if (cmd == "dart-carriage-home") {
        auto task = std::make_shared<manager::Task>(cmd, "弹舱单独归零");
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_home", carriage, CarriageType::HOME, settings.home_timeout_ticks));
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_calibrate", carriage, CarriageType::CALIBRATE, kCalibrateTimeout));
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
        task->then(std::make_shared<CarriageCommandAction>(
            "carriage_goto", carriage, CarriageType::GOTO, settings.action_timeout_ticks,
            target_encoder));
        return task;
    }

    return nullptr;
}

} // namespace rmcs_dart_guidance::v2
