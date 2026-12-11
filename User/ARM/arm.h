#ifndef __ARM_H
#define __ARM_H

#include "main.h"
#include "pad.h"
#include <stdbool.h>
#include <stdint.h>

#define ARM_JOINTS 6

typedef enum { J_BASE=0, J_SHOULDER, J_ELBOW, J_WRIST_P, J_WRIST_R, J_GRIPPER } ArmJoint;

/* 夹爪（J_GRIPPER）：180° 定位舵机 + 丝杠，机械限位 ±60°。
 *    0   = 中位（半开）
 *    负  = 夹紧，-ARM_GRIP_LIMIT_DEG 全夹
 *    正  = 张开，+ARM_GRIP_LIMIT_DEG 全开
 * 和别的关节共用同一套"角度→脉宽"映射（-90°~+90° 对应舵机 0°~180°），
 * 所以 ±60° 实际落在舵机 30°~150°，两端各留 30° 余量，顶不到机械死点。 */
#define ARM_GRIP_LIMIT_DEG  60

enum {
    ARM_ACTION_GRAB = 0,
    ARM_ACTION_RELEASE,
    ARM_ACTION_HOME,
    ARM_ACTION_LB,      /* LB 触发（表在 arm.c，步数随便加删） */
    ARM_ACTION_RB,      /* RB 触发 */
    ARM_ACTION_X,       /* X 触发（原 X 急停已挪到 RS） */
    ARM_ACTION_DPAD_L,  /* 十字键 ← 触发 */
    ARM_ACTION_DPAD_R,  /* 十字键 → 触发 */
    ARM_ACTION_COUNT
};

/* 预设姿态数量（抓取 / 放置固定位置物块），表在 arm.c 里改 */
#define ARM_POSE_COUNT   8

/* 手柄 A / B 键对应的姿态编号（改成你要的那组） */
#define ARM_POSE_BTN_A   1
#define ARM_POSE_BTN_B   4
#define ARM_POSE_MOVE_MS 1000U

void Arm_Init(void);

/* 初始化成功后才打开舵机输出（SERVO_OE 低有效）。
 * 初始化失败时调用它是空操作，输出保持关闭。 */
void Arm_EnableOutputs(void);

void Arm_MoveJoint(ArmJoint j, int16_t deg, uint16_t ms);

void Arm_MoveTo(const int16_t target[ARM_JOINTS], uint16_t ms);

/* 返回姿态表里的一组角度（6 个：底座、大臂、小臂、腕俯仰、腕回转、夹爪）。
 * id 越界返回 0。可直接喂给 Arm_MoveTo(pose, ms)。 */
const int16_t *Arm_GetPose(uint8_t id);

/* 直接走到姿态 id */
void Arm_GotoPose(uint8_t id, uint16_t ms);

void Arm_PlayAction(uint8_t action_id);
bool Arm_IsBusy(void);

void Arm_Tick(void);
#define Arm_Task  Arm_Tick

void Arm_ApplyPad(const Padstate *pad);

void Arm_Stop(void);

int16_t Arm_GetJoint(ArmJoint j);

#endif
