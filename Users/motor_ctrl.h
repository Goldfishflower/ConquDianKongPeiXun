/**
  ******************************************************************************
  * @file    motor_ctrl.h
  * @brief   TB6612电机驱动控制头文件
  *          硬件: 塔克创新TB6612双路电机驱动模块
  *          控制: 左电机(MotorA), 右电机(MotorB)
  *          引脚: AIN1(PG4), AIN2(PG5), BIN1(PG6), BIN2(PG7)
  *          依赖CubeMX已配置的GPIO和TIM4
  ******************************************************************************
  */

#ifndef __MOTOR_CTRL_H__
#define __MOTOR_CTRL_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "main.h"           /* CubeMX生成的引脚定义: AIn1_Pin等 */
#include "pwm_motor.h"
#include <stdbool.h>

/* ========================================== 宏定义 ========================================== */

/* ----- 速度范围配置 ----- */
/* 使用与CubeMX PWM相同的范围 (默认0-99) */
#define MOTOR_SPEED_MAX         99              /* 最大速度值 */
#define MOTOR_SPEED_MIN         0               /* 最小速度值 */

/* ----- 电机方向校正 ----- */
/* 如果电机实际转向与预期相反，修改此宏为1 */
#define MOTOR_L_DIR_REVERSE     1               /* 左电机方向反转: 0=正常, 1=反转 */
#define MOTOR_R_DIR_REVERSE     1               /* 右电机方向反转: 0=正常, 1=反转 */

/* 转向方向校正 (如果左右转反了，改为1) */
#define MOTOR_TURN_REVERSE      0               /* 转向反转: 0=正常, 1=左右转互换 */

/* ----- 转向模式枚举 ----- */
typedef enum {
    TURN_MODE_INPLACE = 0,      /* 原地转向: 两轮反向 */
    TURN_MODE_ARC,              /* 弧线转向: 一轮快一轮慢 */
    TURN_MODE_PIVOT             /* 支点转向: 一轮锁定一轮转动 */
} TurnMode_t;

/* ========================================== 函数声明 ========================================== */

/* ----- 基础运动控制 ----- */
void Motor_Stop(void);                          /* 停止(滑行) */
void Motor_Brake(void);                         /* 制动(刹车) */
void Motor_Forward(int8_t speed);               /* 前进: speed范围0-99 */
void Motor_Backward(int8_t speed);              /* 后退: speed范围0-99 */

/* ----- 差速转向 ----- */
void Motor_TurnLeft(int8_t speed, TurnMode_t mode);
void Motor_TurnRight(int8_t speed, TurnMode_t mode);
void Motor_ForwardLeft(int8_t speed, float ratio);
void Motor_ForwardRight(int8_t speed, float ratio);
void Motor_PivotTurnLeft(int8_t speed);
void Motor_PivotTurnRight(int8_t speed);

/* ----- 原始控制 ----- */
void Motor_SetRaw(int8_t speedL, int8_t speedR);
void Motor_SetLeft(int8_t speed);
void Motor_SetRight(int8_t speed);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_CTRL_H__ */
