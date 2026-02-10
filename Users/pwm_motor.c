/**
  ******************************************************************************
  * @file    pwm_motor.c
  * @brief   TIM4 PWM驱动实现 - 用于电机速度控制
  *          依赖CubeMX已配置的TIM4: CH1(PD12), CH2(PD13)
  *          注意: TIM4初始化由CubeMX完成，本文件只提供占空比设置
  ******************************************************************************
  */

#include "pwm_motor.h"

/* 当前占空比值 (记录用) */
static uint8_t s_pwmLeft = 0;
static uint8_t s_pwmRight = 0;

/**
  * @brief  设置左电机PWM占空比
  * @param  duty: 占空比值 0-MOTOR_PWM_MAX (默认0-99)
  * @retval 无
  * @note   使用CubeMX生成的htim4句柄
  */
void PWM_Motor_SetLeft(uint8_t duty)
{
    if (duty > MOTOR_PWM_MAX) {
        duty = MOTOR_PWM_MAX;
    }
    s_pwmLeft = duty;
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_L_PWM_CH, duty);
}

/**
  * @brief  设置右电机PWM占空比
  * @param  duty: 占空比值 0-MOTOR_PWM_MAX (默认0-99)
  * @retval 无
  */
void PWM_Motor_SetRight(uint8_t duty)
{
    if (duty > MOTOR_PWM_MAX) {
        duty = MOTOR_PWM_MAX;
    }
    s_pwmRight = duty;
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_R_PWM_CH, duty);
}

/**
  * @brief  同时设置左右电机PWM占空比
  * @param  dutyLeft:  左电机占空比 0-MOTOR_PWM_MAX
  * @param  dutyRight: 右电机占空比 0-MOTOR_PWM_MAX
  * @retval 无
  */
void PWM_Motor_SetBoth(uint8_t dutyLeft, uint8_t dutyRight)
{
    PWM_Motor_SetLeft(dutyLeft);
    PWM_Motor_SetRight(dutyRight);
}

/**
  * @brief  停止左电机PWM输出 (占空比置0)
  * @param  无
  * @retval 无
  */
void PWM_Motor_StopLeft(void)
{
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_L_PWM_CH, 0);
    s_pwmLeft = 0;
}

/**
  * @brief  停止右电机PWM输出 (占空比置0)
  * @param  无
  * @retval 无
  */
void PWM_Motor_StopRight(void)
{
    __HAL_TIM_SET_COMPARE(&htim4, MOTOR_R_PWM_CH, 0);
    s_pwmRight = 0;
}

/**
  * @brief  停止所有电机PWM输出
  * @param  无
  * @retval 无
  */
void PWM_Motor_StopAll(void)
{
    PWM_Motor_StopLeft();
    PWM_Motor_StopRight();
}

/**
  * @brief  获取左电机当前PWM占空比
  * @param  无
  * @retval 当前占空比值 0-MOTOR_PWM_MAX
  */
uint8_t PWM_Motor_GetLeft(void)
{
    return s_pwmLeft;
}

/**
  * @brief  获取右电机当前PWM占空比
  * @param  无
  * @retval 当前占空比值 0-MOTOR_PWM_MAX
  */
uint8_t PWM_Motor_GetRight(void)
{
    return s_pwmRight;
}
