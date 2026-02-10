/**
  ******************************************************************************
  * @file    servo.h
  * @brief   SG90舵机控制头文件 (180度版本)
  *          使用TIM5: CH1(PA0), CH2(PA1), CH3(PA2), CH4(PA3)
  *          PWM频率: 50Hz (周期20ms)
  *          脉宽范围: 0.5ms(0度) ~ 2.5ms(180度)
  ******************************************************************************
  */

#ifndef __SERVO_H__
#define __SERVO_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "tim.h"

/* ========================================== 宏定义 ========================================== */

/* TIM5舵机通道定义 */
#define SERVO_TIM               htim5
#define SERVO_CH1               TIM_CHANNEL_1   /* PA0 - 底座旋转 */
#define SERVO_CH2               TIM_CHANNEL_2   /* PA1 - 大臂 */
#define SERVO_CH3               TIM_CHANNEL_3   /* PA2 - 小臂 */
#define SERVO_CH4               TIM_CHANNEL_4   /* PA3 - 爪子 */

/* 舵机数量 */
#define SERVO_NUM               4

/* SG90角度范围 */
#define SERVO_ANGLE_MIN         0       /* 最小角度 */
#define SERVO_ANGLE_MAX         180     /* 最大角度 */

/* PWM脉宽对应值 (ARR=19999, 1MHz计数频率)
 * 0.5ms -> 500  (0度)
 * 1.5ms -> 1500 (90度)
 * 2.5ms -> 2500 (180度)
 */
#define SERVO_PULSE_MIN         500     /* 0度对应脉宽值 */
#define SERVO_PULSE_MAX         2500    /* 180度对应脉宽值 */
#define SERVO_PULSE_MID         1500    /* 90度对应脉宽值 */

/* 舵机编号枚举 */
typedef enum {
    SERVO_BASE = 0,     /* 底座 - CH1 */
    SERVO_ARM_BIG,      /* 大臂 - CH2 */
    SERVO_ARM_SMALL,    /* 小臂 - CH3 */
    SERVO_GRIPPER       /* 爪子 - CH4 */
} ServoID_t;

/* ========================================== 函数声明 ========================================== */

void Servo_Init(void);
void Servo_SetAngle(ServoID_t id, uint8_t angle);
void Servo_SetAngleAll(uint8_t angle1, uint8_t angle2, uint8_t angle3, uint8_t angle4);
void Servo_SetPulse(ServoID_t id, uint16_t pulse);

void Servo_Sweep(ServoID_t id, uint8_t startAngle, uint8_t endAngle, uint16_t stepDelayMs);
void Servo_Sweep_0To180(ServoID_t id, uint16_t stepDelayMs);
void Servo_Sweep_180To0(ServoID_t id, uint16_t stepDelayMs);
void Servo_Sweep_Cycle(ServoID_t id, uint8_t cycles, uint16_t stepDelayMs);

void Servo_ResetAll(void);
uint8_t Servo_GetAngle(ServoID_t id);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_H__ */
