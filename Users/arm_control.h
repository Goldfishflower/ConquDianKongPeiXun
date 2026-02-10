/**
  ******************************************************************************
  * @file    arm_control.h
  * @brief   机械臂协调控制头文件
  *          使用4个舵机:
  *            - A0 (TIM5_CH1/PA0): 底座旋转 (0-180度)
  *            - A1 (TIM5_CH2/PA1): 大臂前后运动
  *            - A2 (TIM5_CH3/PA2): 小臂上下运动 (与A1联动)
  *            - A3 (TIM5_CH4/PA3): 夹子夹紧/放松
  ******************************************************************************
  */

#ifndef __ARM_CONTROL_H__
#define __ARM_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "servo.h"
#include <stdbool.h>

/* ========================================== 宏定义 ========================================== */

/* 机械臂位置限制 */
#define ARM_BASE_MIN        0       /* 底座最左 */
#define ARM_BASE_MAX        180     /* 底座最右 */
#define ARM_BASE_CENTER     90      /* 底座中间 */

#define ARM_BIG_MIN         30      /* 大臂最前(低) */
#define ARM_BIG_MAX         150     /* 大臂最后(高) */

#define ARM_SMALL_MIN       30      /* 小臂最低 */
#define ARM_SMALL_MAX       150     /* 小臂最高 */

#define ARM_GRIP_OPEN       0       /* 夹子完全打开 */
#define ARM_GRIP_CLOSE      120     /* 夹子夹紧 */

/* ========================================== 数据类型 ========================================== */

/* 机械臂姿态结构体 */
typedef struct {
    uint8_t base;       /* 底座角度 0-180 */
    uint8_t big;        /* 大臂角度 */
    uint8_t small;      /* 小臂角度 */
    uint8_t grip;       /* 夹子角度 */
} ArmPose_t;

/* 预定义姿态 */
typedef enum {
    ARM_POSE_HOME = 0,      /* 初始姿态 */
    ARM_POSE_READY,         /* 准备姿态 */
    ARM_POSE_PICK,          /* 夹取姿态 */
    ARM_POSE_PLACE,         /* 放置姿态 */
    ARM_POSE_FOLD           /* 折叠收起 */
} ArmPresetPose_t;

/* ========================================== 函数声明 ========================================== */

/* 初始化 */
void Arm_Init(void);
void Arm_Reset(void);

/* 单个关节控制 */
void Arm_SetBase(uint8_t angle);        /* 底座旋转 */
void Arm_SetBig(uint8_t angle);         /* 大臂前后 */
void Arm_SetSmall(uint8_t angle);       /* 小臂上下 */
void Arm_SetGrip(uint8_t angle);        /* 夹子角度 */

/* 协调运动 (A1和A2联动) */
void Arm_MoveForward(uint8_t distance); /* 往前伸 (distance: 0-100%) */
void Arm_MoveBackward(uint8_t distance);/* 往后缩 */
void Arm_MoveHeight(int8_t height);     /* 调整高度 (-100到+100) */

/* 复合动作 */
void Arm_SetPose(uint8_t base, uint8_t big, uint8_t small, uint8_t grip);
void Arm_SetPresetPose(ArmPresetPose_t pose);

/* 夹子控制 */
void Arm_GripOpen(void);                /* 打开夹子 */
void Arm_GripClose(void);               /* 关闭夹子 */
void Arm_GripToggle(void);              /* 切换夹子状态 */

/* 动作序列 */
void Arm_PickSequence(void);            /* 夹取动作序列 */
void Arm_PlaceSequence(void);           /* 放置动作序列 */

/* 状态获取 */
void Arm_GetPose(ArmPose_t *pose);
bool Arm_IsGripClosed(void);

#ifdef __cplusplus
}
#endif

#endif /* __ARM_CONTROL_H__ */
