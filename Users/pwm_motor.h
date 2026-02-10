/**
  ******************************************************************************
  * @file    pwm_motor.h
  * @brief   TIM4 PWM驱动头文件 - 用于电机速度控制
  *          依赖CubeMX已配置的TIM4: CH1(PD12), CH2(PD13)
  *          PWM范围: 0-99 (由CubeMX的Period值决定)
  ******************************************************************************
  */

#ifndef __PWM_MOTOR_H__
#define __PWM_MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "tim.h"            /* CubeMX生成的TIM头文件，包含htim4 */

/* ========================================== 宏定义 ========================================== */

/* TIM4 PWM通道定义 */
#define MOTOR_L_PWM_CH          TIM_CHANNEL_1   /* 左电机 - PD12 */
#define MOTOR_R_PWM_CH          TIM_CHANNEL_2   /* 右电机 - PD13 */

/* PWM数值范围 (根据CubeMX配置，默认0-99) */
#define MOTOR_PWM_MAX           99      /* 最大占空比数值 */
#define MOTOR_PWM_MIN           0       /* 最小占空比数值 */

/* ========================================== 函数声明 ========================================== */

void PWM_Motor_SetLeft(uint8_t duty);
void PWM_Motor_SetRight(uint8_t duty);
void PWM_Motor_SetBoth(uint8_t dutyLeft, uint8_t dutyRight);
void PWM_Motor_StopLeft(void);
void PWM_Motor_StopRight(void);
void PWM_Motor_StopAll(void);

uint8_t PWM_Motor_GetLeft(void);
uint8_t PWM_Motor_GetRight(void);

#ifdef __cplusplus
}
#endif

#endif /* __PWM_MOTOR_H__ */
