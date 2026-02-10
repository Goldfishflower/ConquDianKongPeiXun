/**
  ******************************************************************************
  * @file    motion_planner.h
  * @brief   运动规划与里程计算头文件
  *          功能: 编码器读取、里程计算、方位跟踪、任务序列执行
  *          使用: TIM2(左轮编码器), TIM3(右轮编码器), MPU6050(方位)
  ******************************************************************************
  */

#ifndef __MOTION_PLANNER_H__
#define __MOTION_PLANNER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "tim.h"
#include "motor_ctrl.h"
#include "mpu6050_i2c2.h"
#include <stdbool.h>
#include <stdint.h>

/* ========================================== 宏定义 ========================================== */

/* 编码器定时器 */
#define ENCODER_LEFT_TIM        TIM2
#define ENCODER_RIGHT_TIM       TIM3

/* 轮子参数 (根据实际电机参数修改) */
/* 减速比1:20, 磁环13线, 四倍频后1040计数/转 */
#define WHEEL_DIAMETER_MM       40.0f       /* 轮子直径 4cm = 40mm */
#define WHEEL_TRACK_MM          130.0f      /* 轮距 13cm = 130mm */
#define WHEEL_RADIUS_MM         (WHEEL_TRACK_MM / 2.0f)  /* 转弯半径65mm */
#define ENCODER_PPR             13          /* 磁环线数 13线 */
#define GEAR_RATIO              20.0f       /* 减速比 1:20 */
#define COUNTS_PER_REV          1040        /* 13 * 20 * 4 = 1040 计数/转 */

/* 计算常数 */
#define MM_PER_PULSE            (3.14159f * WHEEL_DIAMETER_MM / COUNTS_PER_REV)

/* 转向计算: 转90度需要多少编码器计数 */
/* 转90度 = 1/4圆周 = 2*PI*R/4 = PI*R/2 = PI*65/2 = 102mm */
/* 轮子转一圈走125.66mm, 需要102/125.66*1040 = 844计数 */
#define COUNTS_PER_90DEG        850         /* 转90度所需计数(经验值) */

/* 任务参数 - 速度可调，默认较慢 */
#define TASK_SPEED_DEFAULT      30          /* 默认前进速度 30% (较慢) */
#define TASK_SPEED_TURN         25          /* 默认转弯速度 25% (较慢) */
#define TASK_SPEED_SLOW         20          /* 慢速模式 */
#define TASK_SPEED_FAST         60          /* 快速模式 */

/* 里程显示开关 */
extern volatile bool g_odometerAutoDisplay;  /* 实时里程显示开关 */
#define ODO_DISPLAY_INTERVAL    500         /* 里程显示间隔 ms */

/* 方位计算 */
#define YAW_DRIFT_THRESHOLD     5.0f        /* 零偏阈值 °/s */

/* ========================================== 数据类型 ========================================== */

/* 里程数据结构体 */
typedef struct {
    float totalDistance;        /* 总行驶距离 mm */
    float leftDistance;         /* 左轮里程 mm */
    float rightDistance;        /* 右轮里程 mm */
    float deltaDistance;        /* 本次更新行驶距离 mm */
    float currentX;             /* 当前X坐标 mm */
    float currentY;             /* 当前Y坐标 mm */
    float currentYaw;           /* 当前方位角 ° (0=正北, 顺时针增加) */
    float velocity;             /* 当前速度 mm/s */
    float angularVelocity;      /* 角速度 °/s */
} Odometer_t;

/* 编码器数据 */
typedef struct {
    int32_t leftCount;          /* 左轮编码器计数 */
    int32_t rightCount;         /* 右轮编码器计数 */
    int32_t leftDelta;          /* 左轮增量 */
    int32_t rightDelta;         /* 右轮增量 */
} EncoderData_t;

/* 任务类型 */
typedef enum {
    TASK_FORWARD = 0,           /* 前进 mm */
    TASK_BACKWARD,              /* 后退 mm */
    TASK_TURN_LEFT,             /* 左转 ° */
    TASK_TURN_RIGHT,            /* 右转 ° */
    TASK_STOP,                  /* 停止 ms */
    TASK_ARM_POSE,              /* 机械臂姿态 */
    TASK_ARM_GRIP,              /* 机械臂夹爪 */
    TASK_ARM_DELAY,             /* 机械臂延时 */
    TASK_END                    /* 任务结束标记 */
} TaskType_t;

/* 机械臂姿态 */
#define ARM_TASK_HOME   0
#define ARM_TASK_READY  1
#define ARM_TASK_PICK   2
#define ARM_TASK_PLACE  3
#define ARM_TASK_FOLD   4
#define ARM_TASK_CLOSE  5
#define ARM_TASK_OPEN   6

/* 任务结构体 */
typedef struct {
    TaskType_t type;            /* 任务类型 */
    float value;                /* 任务参数 (距离mm 或 角度° 或 时间ms) */
    uint8_t speed;              /* 任务速度 0-99 */
} MotionTask_t;

/* 任务队列 */
#define MAX_TASKS               16
typedef struct {
    MotionTask_t tasks[MAX_TASKS];
    uint8_t head;
    uint8_t tail;
    uint8_t count;
    bool isRunning;
} TaskQueue_t;

/* ========================================== 函数声明 ========================================== */

/* 初始化 */
void MotionPlanner_Init(void);
void MotionPlanner_Reset(void);

/* 编码器读取 */
void Encoder_Read(EncoderData_t *data);
int32_t Encoder_GetLeft(void);
int32_t Encoder_GetRight(void);
void Encoder_Reset(void);
void Encoder_PrintRaw(void);  /* 调试打印 */

/* 里程计算 */
void Odometer_Update(void);
void Odometer_Get(Odometer_t *odo);
void Odometer_Print(void);

/* 方位计算 */
void Heading_Update(float gyroZ);
float Heading_Get(void);
void Heading_Reset(void);

/* 任务系统 */
bool Task_Add(TaskType_t type, float value, uint8_t speed);
bool Task_AddSequence(MotionTask_t *sequence, uint8_t count);
void Task_Clear(void);
void Task_Run(void);
void Task_Stop(void);
bool Task_IsRunning(void);
uint8_t Task_GetRemaining(void);

/* 预设任务 */
void Task_Forward(float distance_mm, uint8_t speed);
void Task_Backward(float distance_mm, uint8_t speed);
void Task_TurnLeft(float angle_deg, uint8_t speed);
void Task_TurnRight(float angle_deg, uint8_t speed);

/* 主循环调用 */
void MotionPlanner_Update(void);  /* 需在主循环中定期调用 */

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_PLANNER_H__ */
