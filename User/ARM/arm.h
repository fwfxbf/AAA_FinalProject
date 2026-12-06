#ifndef __ARM_H
#define __ARM_H

#include "main.h"
#include "pad.h"
#include <stdbool.h>
#include <stdint.h>

#define ARM_JOINTS 6

typedef enum { J_BASE=0, J_SHOULDER, J_ELBOW, J_WRIST_P, J_WRIST_R, J_GRIPPER } ArmJoint;

enum {
    ARM_ACTION_GRAB = 0,
    ARM_ACTION_RELEASE,
    ARM_ACTION_HOME,
    ARM_ACTION_COUNT
};

/* 预设姿态数量（抓取 / 放置固定位置物块），表在 arm.c 里改 */
#define ARM_POSE_COUNT   8

/* 手柄 A / B 键对应的姿态编号（改成你要的那组） */
#define ARM_POSE_BTN_A   1
#define ARM_POSE_BTN_B   4
#define ARM_POSE_MOVE_MS 1000U

void Arm_Init(void);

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
