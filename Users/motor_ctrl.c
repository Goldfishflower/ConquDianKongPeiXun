/**
  ******************************************************************************
  * @file    motor_ctrl.c
  * @brief   TB6612电机驱动控制实现
  *          实现功能: 前进后退、左右转向、差速控制
  *          TB6612真值表:
  *          - 正转: IN1=0, IN2=1
  *          - 反转: IN1=1, IN2=0
  *          - 停止: IN1=0, IN2=0
  *          - 制动: IN1=1, IN2=1
  *          依赖CubeMX已配置的GPIO和TIM4
  ******************************************************************************
  */

#include "motor_ctrl.h"

/**
  * @brief  设置左电机方向
  * @param  in1: AIN1电平 (0或1)
  * @param  in2: AIN2电平 (0或1)
  * @retval 无
  * @note   真值表: 01=正转, 10=反转, 00=停止, 11=制动
  *         使用CubeMX定义的引脚宏
  */
static void Motor_SetDirLeft(uint8_t in1, uint8_t in2)
{
    HAL_GPIO_WritePin(AIn1_GPIO_Port, AIn1_Pin, 
                      (in1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIn2_GPIO_Port, AIn2_Pin, 
                      (in2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * @brief  设置右电机方向
  * @param  in1: BIN1电平 (0或1)
  * @param  in2: BIN2电平 (0或1)
  * @retval 无
  * @note   真值表: 01=正转, 10=反转, 00=停止, 11=制动
  */
static void Motor_SetDirRight(uint8_t in1, uint8_t in2)
{
    HAL_GPIO_WritePin(BIn1_GPIO_Port, BIn1_Pin, 
                      (in1) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIn2_GPIO_Port, BIn2_Pin, 
                      (in2) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * @brief  停止电机(滑行停止)
  * @param  无
  * @retval 无
  * @note   方向置00，PWM置0
  */
void Motor_Stop(void)
{
    Motor_SetDirLeft(0, 0);
    Motor_SetDirRight(0, 0);
    PWM_Motor_StopAll();
}

/**
  * @brief  制动电机(电磁制动)
  * @param  无
  * @retval 无
  * @note   方向置11，PWM置满
  */
void Motor_Brake(void)
{
    Motor_SetDirLeft(1, 1);
    Motor_SetDirRight(1, 1);
    PWM_Motor_SetBoth(MOTOR_SPEED_MAX, MOTOR_SPEED_MAX);
}

/**
  * @brief  设置左电机速度
  * @param  speed: 速度值 -MOTOR_SPEED_MAX ~ +MOTOR_SPEED_MAX (默认-99~+99)
  *                      正值正转, 负值反转, 0停止
  * @retval 无
  */
void Motor_SetLeft(int8_t speed)
{
    uint8_t absSpeed;
    
    /* 速度限幅 */
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX) speed = -MOTOR_SPEED_MAX;
    
    /* 方向校正 */
    #if MOTOR_L_DIR_REVERSE
        speed = -speed;
    #endif
    
    absSpeed = (speed >= 0) ? (uint8_t)speed : (uint8_t)(-speed);
    
    if (speed > 0) {
        /* 正转: AIN1=0, AIN2=1 */
        Motor_SetDirLeft(0, 1);
        PWM_Motor_SetLeft(absSpeed);
    } else if (speed < 0) {
        /* 反转: AIN1=1, AIN2=0 */
        Motor_SetDirLeft(1, 0);
        PWM_Motor_SetLeft(absSpeed);
    } else {
        /* 停止 */
        Motor_SetDirLeft(0, 0);
        PWM_Motor_SetLeft(0);
    }
}

/**
  * @brief  设置右电机速度
  * @param  speed: 速度值 -MOTOR_SPEED_MAX ~ +MOTOR_SPEED_MAX
  *                      正值正转, 负值反转, 0停止
  * @retval 无
  */
void Motor_SetRight(int8_t speed)
{
    uint8_t absSpeed;
    
    /* 速度限幅 */
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    if (speed < -MOTOR_SPEED_MAX) speed = -MOTOR_SPEED_MAX;
    
    /* 方向校正 */
    #if MOTOR_R_DIR_REVERSE
        speed = -speed;
    #endif
    
    absSpeed = (speed >= 0) ? (uint8_t)speed : (uint8_t)(-speed);
    
    if (speed > 0) {
        /* 正转: BIN1=0, BIN2=1 */
        Motor_SetDirRight(0, 1);
        PWM_Motor_SetRight(absSpeed);
    } else if (speed < 0) {
        /* 反转: BIN1=1, BIN2=0 */
        Motor_SetDirRight(1, 0);
        PWM_Motor_SetRight(absSpeed);
    } else {
        /* 停止 */
        Motor_SetDirRight(0, 0);
        PWM_Motor_SetRight(0);
    }
}

/**
  * @brief  原始控制 - 同时设置左右电机速度
  * @param  speedL: 左电机速度 -MOTOR_SPEED_MAX ~ +MOTOR_SPEED_MAX
  * @param  speedR: 右电机速度 -MOTOR_SPEED_MAX ~ +MOTOR_SPEED_MAX
  * @retval 无
  */
void Motor_SetRaw(int8_t speedL, int8_t speedR)
{
    Motor_SetLeft(speedL);
    Motor_SetRight(speedR);
}

/**
  * @brief  前进
  * @param  speed: 速度值 0 ~ MOTOR_SPEED_MAX
  * @retval 无
  */
void Motor_Forward(int8_t speed)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    Motor_SetRaw(speed, speed);
}

/**
  * @brief  后退
  * @param  speed: 速度值 0 ~ MOTOR_SPEED_MAX
  * @retval 无
  */
void Motor_Backward(int8_t speed)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    Motor_SetRaw(-speed, -speed);
}

/**
  * @brief  向左转
  * @param  speed: 转动速度 0 ~ MOTOR_SPEED_MAX
  * @param  mode:  转向模式
  * @retval 无
  * @note   如果左右转反了，修改 MOTOR_TURN_REVERSE 为1
  */
void Motor_TurnLeft(int8_t speed, TurnMode_t mode)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    #if MOTOR_TURN_REVERSE
    /* 转向反转: 实际执行右转动作 */
    switch (mode) {
        case TURN_MODE_INPLACE:
            Motor_SetRaw(speed, -speed);  /* 原地右转逻辑 */
            break;
        case TURN_MODE_ARC:
            Motor_ForwardRight(speed, 0.5f);
            break;
        case TURN_MODE_PIVOT:
            Motor_PivotTurnRight(speed);
            break;
        default:
            break;
    }
    #else
    /* 正常左转 */
    switch (mode) {
        case TURN_MODE_INPLACE:
            Motor_SetRaw(-speed, speed);  /* 左轮反转, 右轮正转 */
            break;
        case TURN_MODE_ARC:
            Motor_ForwardLeft(speed, 0.5f);
            break;
        case TURN_MODE_PIVOT:
            Motor_PivotTurnLeft(speed);
            break;
        default:
            break;
    }
    #endif
}

/**
  * @brief  向右转
  * @param  speed: 转动速度 0 ~ MOTOR_SPEED_MAX
  * @param  mode:  转向模式
  * @retval 无
  */
void Motor_TurnRight(int8_t speed, TurnMode_t mode)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    #if MOTOR_TURN_REVERSE
    /* 转向反转: 实际执行左转动作 */
    switch (mode) {
        case TURN_MODE_INPLACE:
            Motor_SetRaw(-speed, speed);  /* 原地左转逻辑 */
            break;
        case TURN_MODE_ARC:
            Motor_ForwardLeft(speed, 0.5f);
            break;
        case TURN_MODE_PIVOT:
            Motor_PivotTurnLeft(speed);
            break;
        default:
            break;
    }
    #else
    /* 正常右转 */
    switch (mode) {
        case TURN_MODE_INPLACE:
            Motor_SetRaw(speed, -speed);  /* 左轮正转, 右轮反转 */
            break;
        case TURN_MODE_ARC:
            Motor_ForwardRight(speed, 0.5f);
            break;
        case TURN_MODE_PIVOT:
            Motor_PivotTurnRight(speed);
            break;
        default:
            break;
    }
    #endif
}

/**
  * @brief  弧线左转(前进时向左偏)
  * @param  speed: 基准速度 0 ~ MOTOR_SPEED_MAX
  * @param  ratio: 左侧速度比例 0.0 ~ 1.0 (建议0.3~0.7)
  *                ratio=0.3时左轮30%速度，右轮100%速度
  * @retval 无
  */
void Motor_ForwardLeft(int8_t speed, float ratio)
{
    int8_t leftSpeed;
    
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    
    leftSpeed = (int8_t)(speed * ratio);
    Motor_SetRaw(leftSpeed, speed);
}

/**
  * @brief  弧线右转(前进时向右偏)
  * @param  speed: 基准速度 0 ~ MOTOR_SPEED_MAX
  * @param  ratio: 右侧速度比例 0.0 ~ 1.0 (建议0.3~0.7)
  *                ratio=0.3时右轮30%速度，左轮100%速度
  * @retval 无
  */
void Motor_ForwardRight(int8_t speed, float ratio)
{
    int8_t rightSpeed;
    
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    
    rightSpeed = (int8_t)(speed * ratio);
    Motor_SetRaw(speed, rightSpeed);
}

/**
  * @brief  绕左轮旋转(支点左转)
  * @param  speed: 旋转速度 0 ~ MOTOR_SPEED_MAX
  * @retval 无
  */
void Motor_PivotTurnLeft(int8_t speed)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    /* 左轮停止，右轮正转 */
    Motor_SetLeft(0);
    Motor_SetRight(speed);
}

/**
  * @brief  绕右轮旋转(支点右转)
  * @param  speed: 旋转速度 0 ~ MOTOR_SPEED_MAX
  * @retval 无
  */
void Motor_PivotTurnRight(int8_t speed)
{
    if (speed < 0) speed = 0;
    if (speed > MOTOR_SPEED_MAX) speed = MOTOR_SPEED_MAX;
    
    /* 右轮停止，左轮正转 */
    Motor_SetLeft(speed);
    Motor_SetRight(0);
}
