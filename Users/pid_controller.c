/**
  ******************************************************************************
  * @file    pid_controller.c
  * @brief   PID闭环控制实现
  *          实现直线行驶纠偏、方位保持、速度闭环控制
  ******************************************************************************
  */

#include "pid_controller.h"
#include "usart1_comm.h"
#include <math.h>
#include <string.h>

/* PID实例 */
static PID_t s_pidStraight = {0};   /* 直线纠偏PID */
static PID_t s_pidYaw = {0};        /* 方位保持PID */
static PID_t s_pidSpeed = {0};      /* 速度差PID */

/* 控制状态 */
static PID_Mode_t s_currentMode = PID_MODE_NONE;
static float s_targetYaw = 0;       /* 目标方位角 */
static bool s_pidEnabled = true;

/* 实时显示开关 */
volatile bool g_pidAutoDisplay = false;

/**
  * @brief  PID初始化
  * @param  无
  * @retval 无
  */
void PID_Init(void)
{
    /* Init straight PID */
    s_pidStraight.kp = PID_KP_DEFAULT;
    s_pidStraight.ki = PID_KI_DEFAULT;
    s_pidStraight.kd = PID_KD_DEFAULT;
    s_pidStraight.outputMax = PID_OUTPUT_MAX;
    s_pidStraight.outputMin = PID_OUTPUT_MIN;
    s_pidStraight.integralMax = PID_INTEGRAL_MAX;
    s_pidStraight.target = 0;
    
    /* Init yaw hold PID */
    s_pidYaw.kp = PID_KP_YAW;
    s_pidYaw.ki = PID_KI_YAW;
    s_pidYaw.kd = PID_KD_YAW;
    s_pidYaw.outputMax = 25;        /* Yaw control output smaller */
    s_pidYaw.outputMin = -25;
    s_pidYaw.integralMax = 30;
    s_pidYaw.target = 0;
    
    /* Init speed diff PID */
    s_pidSpeed.kp = 0.5f;
    s_pidSpeed.ki = 0.02f;
    s_pidSpeed.kd = 0.1f;
    s_pidSpeed.outputMax = 20;
    s_pidSpeed.outputMin = -20;
    s_pidSpeed.integralMax = 40;
    s_pidSpeed.target = 0;
    
    s_targetYaw = 0;
    s_pidEnabled = true;
    
    USART1_SendString("[PID] Init done\r\n");
    USART1_Printf("  Straight: Kp=%.2f Ki=%.2f Kd=%.2f\r\n", 
                  s_pidStraight.kp, s_pidStraight.ki, s_pidStraight.kd);
    USART1_Printf("  Yaw hold: Kp=%.2f Ki=%.2f Kd=%.2f\r\n", 
                  s_pidYaw.kp, s_pidYaw.ki, s_pidYaw.kd);
}

/**
  * @brief  复位PID
  * @param  无
  * @retval 无
  */
void PID_Reset(void)
{
    memset(&s_pidStraight.error, 0, sizeof(PID_t) - offsetof(PID_t, error));
    memset(&s_pidYaw.error, 0, sizeof(PID_t) - offsetof(PID_t, error));
    memset(&s_pidSpeed.error, 0, sizeof(PID_t) - offsetof(PID_t, error));
    s_targetYaw = 0;
}

/**
  * @brief  设置PID参数
  * @param  kp, ki, kd: PID参数
  * @retval 无
  */
void PID_SetParams(float kp, float ki, float kd)
{
    s_pidStraight.kp = kp;
    s_pidStraight.ki = ki;
    s_pidStraight.kd = kd;
    USART1_Printf("[PID] Params set: Kp=%.2f Ki=%.2f Kd=%.2f\r\n", kp, ki, kd);
}

/**
  * @brief  设置方位PID参数
  * @param  kp, ki, kd: PID参数
  * @retval 无
  */
void PID_SetYawParams(float kp, float ki, float kd)
{
    s_pidYaw.kp = kp;
    s_pidYaw.ki = ki;
    s_pidYaw.kd = kd;
}

/**
  * @brief  PID核心计算
  * @param  pid: PID结构体指针
  * @param  input: 当前输入值
  * @retval 输出值
  */
float PID_Calculate(PID_t *pid, float input)
{
    if (pid == NULL) return 0;
    
    /* Calc error */
    pid->error = pid->target - input;
    
    /* Integral term */
    pid->integral += pid->error;
    /* Integral limit */
    if (pid->integral > pid->integralMax) pid->integral = pid->integralMax;
    if (pid->integral < -pid->integralMax) pid->integral = -pid->integralMax;
    
    /* Derivative term */
    pid->derivative = pid->error - pid->lastError;
    pid->lastError = pid->error;
    
    /* PID calc */
    pid->output = pid->kp * pid->error 
                + pid->ki * pid->integral 
                + pid->kd * pid->derivative;
    
    /* Output limit */
    if (pid->output > pid->outputMax) pid->output = pid->outputMax;
    if (pid->output < pid->outputMin) pid->output = pid->outputMin;
    
    return pid->output;
}

/**
  * @brief  设置PID目标值
  * @param  pid: PID结构体指针
  * @param  target: 目标值
  * @retval 无
  */
void PID_SetTarget(PID_t *pid, float target)
{
    if (pid != NULL) {
        pid->target = target;
    }
}

/**
  * @brief  复位PID积分项
  * @param  pid: PID结构体指针
  * @retval 无
  */
void PID_ResetIntegral(PID_t *pid)
{
    if (pid != NULL) {
        pid->integral = 0;
    }
}

/**
  * @brief  直线行驶纠偏控制 (核心函数)
  * @param  currentYaw: 当前方位角
  * @param  targetYaw: 目标方位角
  * @param  baseSpeed: 基础速度
  * @retval 速度修正值 (加到左轮，减到右轮)
  * @note   返回值范围: -30 到 +30
  */
int8_t PID_StraightControl(float currentYaw, float targetYaw, int8_t baseSpeed)
{
    float correction;
    float error;
    
    if (!s_pidEnabled) return 0;
    
    /* Calc yaw error (handle 0/360 wrap) */
    error = targetYaw - currentYaw;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    
    /* Set target and calc */
    s_pidStraight.target = 0;  /* Target is error=0 */
    correction = PID_Calculate(&s_pidStraight, -error);  /* 误差取反 */
    
    /* Adjust correction by speed (reduce at low speed) */
    if (baseSpeed < 20) {
        correction *= 0.5f;
    }
    
    return (int8_t)correction;
}

/**
  * @brief  方位保持控制
  * @param  currentYaw: 当前方位角
  * @param  targetYaw: 目标方位角
  * @retval 转向速度修正值
  */
int8_t PID_YawHold(float currentYaw, float targetYaw)
{
    float error;
    
    if (!s_pidEnabled) return 0;
    
    /* Calc yaw error */
    error = targetYaw - currentYaw;
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    
    s_pidYaw.target = 0;
    return (int8_t)PID_Calculate(&s_pidYaw, -error);
}

/**
  * @brief  速度差闭环控制 (基于编码器)
  * @param  leftSpeed: 左轮速度 (计数/采样周期)
  * @param  rightSpeed: 右轮速度 (计数/采样周期)
  * @retval 速度修正值
  */
int8_t PID_SpeedDiff(int32_t leftSpeed, int32_t rightSpeed)
{
    float diff;
    
    if (!s_pidEnabled) return 0;
    
    /* Calc speed diff */
    diff = (float)(leftSpeed - rightSpeed);
    
    return (int8_t)PID_Calculate(&s_pidSpeed, diff);
}

/**
  * @brief  打印PID状态 (调试)
  * @param  无
  * @retval 无
  */
void PID_PrintStatus(void)
{
    USART1_SendString("\r\n========== PID Status ==========\r\n");
    USART1_Printf("Straight PID:\r\n");
    USART1_Printf("  Kp=%.2f Ki=%.2f Kd=%.2f\r\n", 
                  s_pidStraight.kp, s_pidStraight.ki, s_pidStraight.kd);
    USART1_Printf("  Err=%.2f Int=%.2f Out=%.2f\r\n",
                  s_pidStraight.error, s_pidStraight.integral, s_pidStraight.output);
    
    USART1_Printf("Yaw PID:\r\n");
    USART1_Printf("  Err=%.2f Out=%.2f\r\n",
                  s_pidYaw.error, s_pidYaw.output);
    USART1_SendString("============================\r\n");
}

/**
  * @brief  在线调参
  * @param  param: 'p'=P, 'i'=I, 'd'=D
  * @param  value: 新值
  * @retval 无
  */
void PID_TuneParam(char param, float value)
{
    switch (param) {
        case 'p':
        case 'P':
            s_pidStraight.kp = value;
            USART1_Printf("[PID Tune] Kp = %.3f\r\n", value);
            break;
        case 'i':
        case 'I':
            s_pidStraight.ki = value;
            USART1_Printf("[PID Tune] Ki = %.3f\r\n", value);
            break;
        case 'd':
        case 'D':
            s_pidStraight.kd = value;
            USART1_Printf("[PID Tune] Kd = %.3f\r\n", value);
            break;
        default:
            USART1_SendString("[PID Tune] Bad param, use p/i/d\r\n");
            break;
    }
}

/**
  * @brief  PID显示开关
  * @param  enable: true=开启, false=关闭
  * @retval 无
  */
void PID_EnableDisplay(bool enable)
{
    g_pidAutoDisplay = enable;
    if (enable) {
        USART1_SendString("[PID] Display ON\r\n");
    } else {
        USART1_SendString("[PID] Display OFF\r\n");
    }
}
