/**
  ******************************************************************************
  * @file    arm_demo.h
  * @brief   机械臂夹取演示程序头文件
  ******************************************************************************
  */

#ifndef __ARM_DEMO_H__
#define __ARM_DEMO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/* 初始化 */
void ArmDemo_Init(void);

/* 命令处理 */
void ArmDemo_ProcessCommand(char *cmd);

/* 演示控制 */
void ArmDemo_StartPick(void);    /* 开始夹取演示 */
void ArmDemo_StartPlace(void);   /* 开始放置演示 */
void ArmDemo_StartFull(void);    /* 开始完整流程 */
void ArmDemo_Stop(void);         /* 停止演示 */

/* 状态更新 - 在主循环中调用 */
void ArmDemo_Update(void);

/* 状态查询 */
bool ArmDemo_IsRunning(void);

#ifdef __cplusplus
}
#endif

#endif /* __ARM_DEMO_H__ */
