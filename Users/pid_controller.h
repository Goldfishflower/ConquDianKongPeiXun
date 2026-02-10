/**
  ******************************************************************************
  * @file    pid_controller.h
  * @brief   PID闭环控制头文件
  *          功能: 直线行驶纠偏、方位保持、速度闭环
  *          输入: MPU6050(方位角)、编码器(轮速差)
  *          输出: 左右电机速度修正值
  ******************************************************************************
  */

#ifndef __PID_CONTROLLER_H__
#define __PID_CONTROLLER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ========================================== 宏定义 ========================================== */

/* PID参数默认值 - 加强版，适合配重不均的小车 */
#define PID_KP_DEFAULT          8.0f        /* 比例系数增大 - 快速响应 */
#define PID_KI_DEFAULT          0.5f        /* 积分系数增大 - 消除静差 */
#define PID_KD_DEFAULT          2.0f        /* 微分系数增大 - 抑制超调 */

#define PID_KP_YAW              5.0f        /* 方位控制P参数加强 */
#define PID_KI_YAW              0.2f
#define PID_KD_YAW              1.0f

/* 编码器速度差PID - 用于走直线 */
#define PID_KP_SPEED            1.5f        /* 速度差比例 */
#define PID_KI_SPEED            0.1f
#define PID_KD_SPEED            0.5f

/* 输出限制 */
#define PID_OUTPUT_MAX          30          /* 最大修正量 ±30 */
#define PID_OUTPUT_MIN          (-30)
#define PID_INTEGRAL_MAX        50          /* 积分限幅 */

/* 控制模式 */
typedef enum {
    PID_MODE_NONE = 0,          /* 无PID控制 */
    PID_MODE_STRAIGHT,          /* 直线纠偏模式 */
    PID_MODE_YAW_HOLD,          /* 方位保持模式 */
    PID_MODE_SPEED              /* 速度闭环模式 */
} PID_Mode_t;

/* PID结构体 */
typedef struct {
    float kp, ki, kd;           /* PID参数 */
    float target;               /* 目标值 */
    float error;                /* 当前误差 */
    float lastError;            /* 上一次误差 */
    float integral;             /* 积分累积 */
    float derivative;           /* 微分项 */
    float output;               /* 输出值 */
    float outputMax, outputMin; /* 输出限制 */
    float integralMax;          /* 积分限制 */
} PID_t;

/* ========================================== 函数声明 ========================================== */

/* 初始化 */
void PID_Init(void);
void PID_Reset(void);

/* PID参数设置 */
void PID_SetParams(float kp, float ki, float kd);
void PID_SetYawParams(float kp, float ki, float kd);

/* 核心控制函数 */
int8_t PID_StraightControl(float currentYaw, float targetYaw, int8_t baseSpeed);
int8_t PID_YawHold(float currentYaw, float targetYaw);
int8_t PID_SpeedDiff(int32_t leftSpeed, int32_t rightSpeed);

/* 计算函数 */
float PID_Calculate(PID_t *pid, float input);
void PID_SetTarget(PID_t *pid, float target);
void PID_ResetIntegral(PID_t *pid);

/* 调试 */
void PID_PrintStatus(void);
void PID_TuneParam(char param, float value);  /* 'p','i','d' */

/* 实时显示开关 */
extern volatile bool g_pidAutoDisplay;
void PID_EnableDisplay(bool enable);

#ifdef __cplusplus
}
#endif

#endif /* __PID_CONTROLLER_H__ */
