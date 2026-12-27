#pragma once

#include <cstdint>

#include <rmcs_dart_guidance/msg/mechanism_status.hpp>

namespace rmcs_dart_guidance::msg {

// 同步带上层动作类型（仅描述通用物理能力，不含具体业务阶段名）
enum class BeltActionType : uint8_t {
    IDLE = 0,
    RELEASE = 1,          // 放手（全写 NaN，由弹簧推回顶部零点）
    HOLD = 2,             // 零速保持
    HOME_TO_STALL = 3,    // 上推至机械顶堵转（归零力矩）
    RETURN_TO_STALL = 4,  // 空载上推回顶至堵转
    MOVE_REL = 5,         // 从当前角起相对位移（走梯形规划）
    CALIBRATE = 6,        // 标零脉冲（维持数 tick）
    PULL_TO_TRIGGER = 7,  // 分段下拉：低速过碰撞点 → 不断速加速 → 到底前减速
    GOTO = 8,             // 走到相对软件零点的绝对目标角（需先 CALIBRATE 标定软件零点；成功后保持位置闭环）
};

struct BeltActionCommand {
    uint32_t seq{0};                       // 单调递增订单号，防止连发同指令状态误判
    BeltActionType type{BeltActionType::IDLE};
    double distance{0.0};                  // MOVE_REL/PULL_TO_TRIGGER 为相对位移；GOTO 为相对软件零点的目标角（rad）
    double velocity{0.0};                  // >0 时覆盖组件默认速度；<=0 用组件 yaml 默认值
    double torque_limit{0.0};              // >0 时覆盖组件默认力矩上限；<=0 用组件 yaml 默认值
    double approach_distance{0.0};         // >0 时覆盖碰撞切换距离（rad）
    double approach_velocity{0.0};         // >0 时覆盖低速靠近速度（rad/s）
    double target_angle{0.0};              // 仅 GOTO 使用：相对软件零点的目标角度（rad，向下为负）
};

// 弹舱上层动作类型
enum class CarriageActionType : uint8_t {
    IDLE = 0,
    HOLD = 1,       // 零速刹停
    HOME = 2,       // 撞微动开关 → 反向退离
    GOTO = 3,       // 位置 PID 控转到目标相对编码器位置（counts）
    CALIBRATE = 4,  // 标零脉冲
};

struct CarriageActionCommand {
    uint32_t seq{0};
    CarriageActionType type{CarriageActionType::IDLE};
    int64_t target_encoder{0};             // GOTO 目标编码器位置（相对软件零点，counts）
};

// 4z 底座调平上层动作类型
enum class ChassisActionType : uint8_t {
    IDLE = 0,
    HOLD = 1,            // 四腿零速刹停
    ZERO_CALIBRATE = 2,  // 四腿下行找底部微动 → 全部触底锁存零点 → 同步上行回退
    LEVEL = 3,           // 四轴调平 → 找参考腿触底 → 三轴最终调平
};

struct ChassisActionCommand {
    uint32_t seq{0};
    ChassisActionType type{ChassisActionType::IDLE};
};

// 装填机构（LK 升降 + 挡镖 PWM 舵机）原子动作类型
enum class FillingActionType : uint8_t {
    IDLE = 0,
    HOLD = 1,             // LK 速度 0 保持，挡镖舵机回挡镖位（故障安全态，防掉镖）
    UP_TO_LIMIT = 2,      // LK 定速向上运行到上极限
    DOWN_TO_LIMIT = 3,    // LK 定速向下运行到下极限（任务应先确保挡镖舵机在挡镖位）
    SERVO_BLOCK = 4,      // 挡镖舵机到挡镖位（只写舵机口，机械自分镖不做精密下放时序）
    SERVO_RELEASE = 5,    // 挡镖舵机到放平位（只写舵机口）
    SAFE_HOLD = 6,        // 故障安全态：LK 停住且挡镖舵机回挡镖位（仅供 safe_stop 使用）
};

struct FillingActionCommand {
    uint32_t seq{0};
    FillingActionType type{FillingActionType::IDLE};
};

// 机构执行组件回执（ack_seq 必须等于下发的 seq 才代表对应命令的状态）
struct ActionFeedback {
    uint32_t ack_seq{0};
    MechanismStatus status{MechanismStatus::IDLE};
};

} // namespace rmcs_dart_guidance::msg
