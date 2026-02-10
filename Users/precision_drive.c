/**
  ******************************************************************************
  * @file    precision_drive.c
  * @brief   毫米级高精度运动控制实现
  *          1ms控制周期，编码器实时闭环
  ******************************************************************************
  */

#include "precision_drive.h"
#include "motion_planner.h"
#include "motor_ctrl.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>

/* 全局控制结构体 */
static PrecisionDrive_t s_pd = {0};

/* 编码器上一次值，用于计算速度 */
static int32_t s_lastLeft = 0;
static int32_t s_lastRight = 0;

/**
  * @brief  初始化高精度驱动
  * @param  无
  * @retval 无
  */
void PrecisionDrive_Init(void)
{
    memset(&s_pd, 0, sizeof(s_pd));
    s_lastLeft = Encoder_GetLeft();
    s_lastRight = Encoder_GetRight();
    USART1_SendString("[PrecDrive] Init done, 1ms cycle\r\n");
    USART1_Printf("  mm/count=%.4f, target +/-1mm\r\n", MM_PER_COUNT);
}

/**
  * @brief  复位
  * @param  无
  * @retval 无
  */
void PrecisionDrive_Reset(void)
{
    s_pd.isRunning = false;
    s_pd.isArrived = false;
    s_pd.leftIntegral = 0;
    s_pd.rightIntegral = 0;
    s_pd.syncIntegral = 0;
    Motor_Stop();
}

/**
  * @brief  设置目标前进距离（毫米级）
  * @param  distance_mm: 距离 mm（正数前进，负数后退）
  * @param  maxSpeed: 最大速度 0-99
  * @retval 无
  */
void PrecisionDrive_ForwardMM(int32_t distance_mm, uint8_t maxSpeed)
{
    int32_t counts = (int32_t)(distance_mm / MM_PER_COUNT);
    
    /* 记录起始位置 */
    int32_t startL = Encoder_GetLeft();
    int32_t startR = Encoder_GetRight();
    
    /* 设置目标 */
    s_pd.targetLeft = startL + counts;
    s_pd.targetRight = startR + counts;
    s_pd.targetDiff = 0;  /* 直线行驶，目标差速为0 */
    
    s_pd.basePwm = maxSpeed;
    s_pd.isRunning = true;
    s_pd.isArrived = false;
    s_pd.stableCount = 0;
    
    /* 清空积分 */
    s_pd.leftIntegral = 0;
    s_pd.rightIntegral = 0;
    s_pd.syncIntegral = 0;
    
    USART1_Printf("\r\n[Fwd] Target %dmm = %d cnt\r\n", distance_mm, counts);
    USART1_Printf("  L: %d -> %d\r\n", startL, s_pd.targetLeft);
    USART1_Printf("  R: %d -> %d\r\n", startR, s_pd.targetRight);
}

/**
  * @brief  设置目标后退距离
  * @param  distance_mm: 距离 mm（正数）
  * @param  maxSpeed: 最大速度
  * @retval 无
  */
void PrecisionDrive_BackwardMM(int32_t distance_mm, uint8_t maxSpeed)
{
    PrecisionDrive_ForwardMM(-distance_mm, maxSpeed);
}

/**
  * @brief  核心控制算法 - 每1ms调用
  * @param  无
  * @retval 无
  */
void PrecisionDrive_Update(void)
{
    if (!s_pd.isRunning) return;
    
    /* 1. 读取当前编码器 */
    s_pd.currentLeft = Encoder_GetLeft();
    s_pd.currentRight = Encoder_GetRight();
    
    /* 2. 计算当前差速 */
    s_pd.currentDiff = s_pd.currentLeft - s_pd.currentRight;
    
    /* 3. 计算速度（微分） */
    s_pd.speedLeft = s_pd.currentLeft - s_lastLeft;
    s_pd.speedRight = s_pd.currentRight - s_lastRight;
    s_lastLeft = s_pd.currentLeft;
    s_lastRight = s_pd.currentRight;
    
    /* 4. 计算位置误差 */
    s_pd.leftError = s_pd.targetLeft - s_pd.currentLeft;
    s_pd.rightError = s_pd.targetRight - s_pd.currentRight;
    
    /* 5. 计算同步误差（关键！保持左右轮一致） */
    s_pd.syncError = s_pd.currentDiff - s_pd.targetDiff;
    
    /* 6. 检查是否到达 */
    float leftErrMM = s_pd.leftError * MM_PER_COUNT;
    float rightErrMM = s_pd.rightError * MM_PER_COUNT;
    
    if (fabs(leftErrMM) < POS_ERROR_MM && fabs(rightErrMM) < POS_ERROR_MM) {
        s_pd.stableCount++;
        if (s_pd.stableCount > 50) {  /* 稳定50ms认为到达 */
            s_pd.isArrived = true;
            s_pd.isRunning = false;
            Motor_Stop();
            USART1_Printf("[Arrived] L err %.2fmm, R err %.2fmm\r\n", 
                         leftErrMM, rightErrMM);
            return;
        }
    } else {
        s_pd.stableCount = 0;
    }
    
    /* 7. 位置环PID计算目标速度 */
    float targetSpeedL = POS_KP * s_pd.leftError;
    float targetSpeedR = POS_KP * s_pd.rightError;
    
    /* 限制目标速度 */
    if (targetSpeedL > s_pd.basePwm) targetSpeedL = s_pd.basePwm;
    if (targetSpeedL < -s_pd.basePwm) targetSpeedL = -s_pd.basePwm;
    if (targetSpeedR > s_pd.basePwm) targetSpeedR = s_pd.basePwm;
    if (targetSpeedR < -s_pd.basePwm) targetSpeedR = -s_pd.basePwm;
    
    /* 8. 速度环PID */
    float speedErrorL = targetSpeedL - s_pd.speedLeft;
    float speedErrorR = targetSpeedR - s_pd.speedRight;
    
    s_pd.leftIntegral += speedErrorL;
    s_pd.rightIntegral += speedErrorR;
    
    /* 积分限幅 */
    if (s_pd.leftIntegral > 1000) s_pd.leftIntegral = 1000;
    if (s_pd.leftIntegral < -1000) s_pd.leftIntegral = -1000;
    if (s_pd.rightIntegral > 1000) s_pd.rightIntegral = 1000;
    if (s_pd.rightIntegral < -1000) s_pd.rightIntegral = -1000;
    
    float pwmL = SPEED_KP * speedErrorL + SPEED_KI * s_pd.leftIntegral;
    float pwmR = SPEED_KP * speedErrorR + SPEED_KI * s_pd.rightIntegral;
    
    /* 9. 同步修正（最关键！） */
    s_pd.syncIntegral += s_pd.syncError;
    if (s_pd.syncIntegral > 500) s_pd.syncIntegral = 500;
    if (s_pd.syncIntegral < -500) s_pd.syncIntegral = -500;
    
    float syncCorrection = SYNC_KP * s_pd.syncError + SYNC_KI * s_pd.syncIntegral;
    
    /* 向左偏（左轮慢）时，减小右轮PWM或增加左轮PWM */
    pwmL += syncCorrection;   /* 左轮慢时增加 */
    pwmR -= syncCorrection;   /* 右轮快时减小 */
    
    /* 10. 输出限幅 */
    s_pd.pwmLeft = (int16_t)pwmL;
    s_pd.pwmRight = (int16_t)pwmR;
    
    if (s_pd.pwmLeft > PWM_MAX) s_pd.pwmLeft = PWM_MAX;
    if (s_pd.pwmLeft < -PWM_MAX) s_pd.pwmLeft = -PWM_MAX;
    if (s_pd.pwmRight > PWM_MAX) s_pd.pwmRight = PWM_MAX;
    if (s_pd.pwmRight < -PWM_MAX) s_pd.pwmRight = -PWM_MAX;
    
    /* 11. 死区处理 */
    if (s_pd.pwmLeft > 0 && s_pd.pwmLeft < PWM_DEAD_ZONE) s_pd.pwmLeft = PWM_DEAD_ZONE;
    if (s_pd.pwmLeft < 0 && s_pd.pwmLeft > -PWM_DEAD_ZONE) s_pd.pwmLeft = -PWM_DEAD_ZONE;
    if (s_pd.pwmRight > 0 && s_pd.pwmRight < PWM_DEAD_ZONE) s_pd.pwmRight = PWM_DEAD_ZONE;
    if (s_pd.pwmRight < 0 && s_pd.pwmRight > -PWM_DEAD_ZONE) s_pd.pwmRight = -PWM_DEAD_ZONE;
    
    /* 12. 输出到电机 */
    Motor_SetRaw((int8_t)s_pd.pwmLeft, (int8_t)s_pd.pwmRight);
}

/**
  * @brief  检查是否到达
  * @param  无
  * @retval true:已到达
  */
bool PrecisionDrive_IsArrived(void)
{
    return s_pd.isArrived;
}

/**
  * @brief  等待运动完成
  * @param  无
  * @retval 无
  */
void PrecisionDrive_WaitFinish(void)
{
    while (s_pd.isRunning) {
        PrecisionDrive_Update();
        osDelay(1);
    }
}

/**
  * @brief  打印状态
  * @param  无
  * @retval 无
  */
void PrecisionDrive_PrintStatus(void)
{
    float leftMM = s_pd.currentLeft * MM_PER_COUNT;
    float rightMM = s_pd.currentRight * MM_PER_COUNT;
    float targetMM = s_pd.targetLeft * MM_PER_COUNT;
    
    USART1_SendString("\r\n========== PrecDrive Status ==========\r\n");
    USART1_Printf("Target: %.1fmm\r\n", targetMM);
    USART1_Printf("L now: %.1fmm (PWM=%d)\r\n", leftMM, s_pd.pwmLeft);
    USART1_Printf("R now: %.1fmm (PWM=%d)\r\n", rightMM, s_pd.pwmRight);
    USART1_Printf("Sync err: %d cnt = %.2fmm\r\n", 
                  s_pd.syncError, s_pd.syncError * MM_PER_COUNT);
    USART1_Printf("State: %s\r\n", s_pd.isArrived ? "Arrived" : (s_pd.isRunning ? "Running" : "Stop"));
    USART1_SendString("====================================\r\n");
}

/**
  * @brief  打印编码器值
  * @param  无
  * @retval 无
  */
void PrecisionDrive_PrintEncoder(void)
{
    int32_t left = Encoder_GetLeft();
    int32_t right = Encoder_GetRight();
    USART1_Printf("Enc: L=%d(%.2fmm) R=%d(%.2fmm) Diff=%d\r\n",
                  left, left*MM_PER_COUNT,
                  right, right*MM_PER_COUNT,
                  left-right);
}
