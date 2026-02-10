/**
  ******************************************************************************
  * @file    precision_drive.h
  * @brief   毫米级高精度运动控制头文件
  *          功能: 编码器实时闭环、左右轮同步、毫米级定位
  *          精度目标: ±1mm
  ******************************************************************************
  */

#ifndef __PRECISION_DRIVE_H__
#define __PRECISION_DRIVE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ========================================== 配置参数 ========================================== */

/* 控制周期 - 1ms高速控制 */
#define CTRL_PERIOD_MS          1
#define CTRL_FREQ_HZ            1000

/* 编码器每个脉冲的距离 mm */
#define MM_PER_COUNT            0.1208f     /* 40mm*PI/1040 = 0.1208mm */

/* 速度环PID参数 - 快速响应 */
#define SPEED_KP                0.8f        /* 速度比例 */
#define SPEED_KI                0.05f       /* 速度积分 */
#define SPEED_KD                0.1f        /* 速度微分 */

/* 位置环PID参数 - 精确定位 */
#define POS_KP                  2.0f
#define POS_KI                  0.1f
#define POS_KD                  0.5f

/* 同步环PID - 左右轮同步 */
#define SYNC_KP                 1.0f        /* 同步修正强度 */
#define SYNC_KI                 0.02f

/* 输出限制 */
#define PWM_MAX                 99
#define PWM_MIN                 0
#define PWM_DEAD_ZONE           5           /* 死区，低于此值电机不转 */

/* 误差阈值 */
#define POS_ERROR_MM            1.0f        /* 位置误差阈值 1mm */
#define SYNC_ERROR_COUNTS       2           /* 同步误差阈值 2个脉冲 ≈ 0.24mm */

/* ========================================== 数据类型 ========================================== */

typedef struct {
    /* 目标值 */
    int32_t targetLeft;         /* 左轮目标计数 */
    int32_t targetRight;        /* 右轮目标计数 */
    int32_t targetDiff;         /* 目标差速（转弯用） */
    
    /* 当前值 */
    int32_t currentLeft;        /* 左轮当前计数 */
    int32_t currentRight;       /* 右轮当前计数 */
    int32_t currentDiff;        /* 当前差速 */
    
    /* 速度 */
    int32_t speedLeft;          /* 左轮速度 计数/控制周期 */
    int32_t speedRight;         /* 右轮速度 */
    
    /* PID状态 - 左轮 */
    float leftError;
    float leftErrorLast;
    float leftIntegral;
    
    /* PID状态 - 右轮 */
    float rightError;
    float rightErrorLast;
    float rightIntegral;
    
    /* 同步PID状态 */
    float syncError;
    float syncIntegral;
    
    /* 输出 */
    int16_t pwmLeft;
    int16_t pwmRight;
    int16_t basePwm;            /* 基础PWM */
    
    /* 状态 */
    bool isRunning;
    bool isArrived;
    uint32_t stableCount;       /* 稳定计数 */
} PrecisionDrive_t;

/* ========================================== 函数声明 ========================================== */

void PrecisionDrive_Init(void);
void PrecisionDrive_Reset(void);

/* 运动命令 */
void PrecisionDrive_ForwardMM(int32_t distance_mm, uint8_t maxSpeed);
void PrecisionDrive_BackwardMM(int32_t distance_mm, uint8_t maxSpeed);
void PrecisionDrive_TurnLeftDeg(int32_t angle, uint8_t maxSpeed);
void PrecisionDrive_TurnRightDeg(int32_t angle, uint8_t maxSpeed);

/* 实时控制 */
void PrecisionDrive_Update(void);  /* 每1ms调用 */
bool PrecisionDrive_IsArrived(void);
void PrecisionDrive_WaitFinish(void);

/* 调试 */
void PrecisionDrive_PrintStatus(void);
void PrecisionDrive_PrintEncoder(void);

#ifdef __cplusplus
}
#endif

#endif /* __PRECISION_DRIVE_H__ */
