/**
  ******************************************************************************
  * @file    wheel_ctrl.h
  * @brief   简单直接的轮子编码器控制头文件
  *          只用编码器计数，不考虑MPU6050
  *          功能: 读距离、控制轮子转指定圈数
  ******************************************************************************
  */

#ifndef __WHEEL_CTRL_H__
#define __WHEEL_CTRL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* ========================================== 参数配置 ========================================== */

/* 轮子参数 */
#define WHEEL_DIAMETER_MM       40.0f       /* 轮子直径 mm */
#define WHEEL_PERIMETER_MM      125.66f     /* 轮子周长 = PI * 40 */

/* 编码器参数 */
#define ENCODER_COUNTS_PER_REV  1040        /* 一圈1040个计数 */

/* 计算: 每个计数多少 mm (如果precision_drive.h已定义则使用其定义) */
#ifndef MM_PER_COUNT
#define MM_PER_COUNT            (WHEEL_PERIMETER_MM / ENCODER_COUNTS_PER_REV)  /* 0.1208mm */
#endif

/* 速度设置 */
#define WHEEL_SPEED_LOW         20          /* 低速 20% */
#define WHEEL_SPEED_MID         40          /* 中速 40% */
#define WHEEL_SPEED_HIGH        60          /* 高速 60% */

/* 误差阈值 */
#define WHEEL_POS_THRESHOLD     5           /* 位置误差阈值 5个计数 ≈ 0.6mm */

/* ========================================== 数据类型 ========================================== */

typedef enum {
    WHEEL_STATE_STOP = 0,       /* 停止 */
    WHEEL_STATE_RUNNING,        /* 运行中 */
    WHEEL_STATE_ARRIVED         /* 已到达 */
} WheelState_t;

typedef struct {
    /* 目标 */
    int32_t targetLeft;         /* 左轮目标计数 */
    int32_t targetRight;        /* 右轮目标计数 */
    
    /* 起点 */
    int32_t startLeft;          /* 左轮起始计数 */
    int32_t startRight;         /* 右轮起始计数 */
    
    /* 当前 */
    int32_t currentLeft;        /* 左轮当前计数 */
    int32_t currentRight;       /* 右轮当前计数 */
    
    /* 速度 */
    int8_t speedLeft;           /* 左轮速度 */
    int8_t speedRight;          /* 右轮速度 */
    int8_t maxSpeedLeft;        /* 左轮最大速度(用于减速) */
    int8_t maxSpeedRight;       /* 右轮最大速度 */
    
    /* 状态 */
    WheelState_t state;
    uint32_t stopDelay;         /* 停止延时计数 */
    
} WheelCtrl_t;

/* ========================================== 函数声明 ========================================== */

/* 初始化 */
void WheelCtrl_Init(void);
void WheelCtrl_Reset(void);
void WheelCtrl_Stop(void);                            /* 紧急停止 */

/* 查询状态 */
int32_t WheelCtrl_GetLeftCount(void);
int32_t WheelCtrl_GetRightCount(void);
float WheelCtrl_GetLeftDistanceMM(void);
float WheelCtrl_GetRightDistanceMM(void);
float WheelCtrl_GetAvgDistanceMM(void);
bool WheelCtrl_IsRunning(void);                       /* 检查是否正在运行 */

/* 控制单轮 - 转指定圈数 */
void WheelCtrl_LeftRev(float revs, int8_t speed);     /* 左轮转N圈，正数正转，负数反转 */
void WheelCtrl_RightRev(float revs, int8_t speed);    /* 右轮转N圈 */

/* 控制双轮 */
void WheelCtrl_BothRev(float revs, int8_t speed);     /* 两轮一起转N圈（走直线）*/
void WheelCtrl_TurnRev(float revs, int8_t speed);     /* 两轮相反转N圈（原地转）*/

/* 控制距离 mm */
void WheelCtrl_ForwardMM(int32_t mm, int8_t speed);   /* 前进X毫米 */
void WheelCtrl_BackwardMM(int32_t mm, int8_t speed);  /* 后退X毫米 */

/* 实时控制 - 每10ms调用 */
void WheelCtrl_Update(void);

/* 等待完成 */
bool WheelCtrl_IsArrived(void);
void WheelCtrl_WaitFinish(void);

/* 调试 */
void WheelCtrl_PrintStatus(void);
void WheelCtrl_PrintDebug(void);                      /* 打印详细调试信息 */
void WheelCtrl_SetDebug(bool enable);                 /* 设置调试输出开关 */

#ifdef __cplusplus
}
#endif

#endif /* __WHEEL_CTRL_H__ */
