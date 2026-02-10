/**
  ******************************************************************************
  * @file    cmd_handler.h
  * @brief   串口指令控制头文件
  *          通过PC端发送指令控制小车运动和机械臂
  *          指令格式: "命令 参数1 参数2\n"
  ******************************************************************************
  */

#ifndef __CMD_HANDLER_H__
#define __CMD_HANDLER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"
#include "key_control.h"      /* 包含KeyID_t定义 */
#include "precision_drive.h"  /* 高精度驱动 */
#include <stdbool.h>

/* ========================================== 宏定义 ========================================== */

/* 接收缓冲区大小 */
#define CMD_BUF_SIZE            64
#define CMD_MAX_ARGS            4       /* 最大参数个数 */

/* ========================================== 函数声明 ========================================== */

void CMD_Init(void);
void CMD_Process(void);
void CMD_Parse(char *cmdLine);

/* 指令执行函数 */
void CMD_Help(void);
void CMD_Stop(void);
void CMD_Stop(void);
void CMD_Forward(int8_t speed);
void CMD_Backward(int8_t speed);
void CMD_TurnLeft(int8_t speed, uint8_t mode);
void CMD_TurnRight(int8_t speed, uint8_t mode);
void CMD_ServoSet(uint8_t id, uint8_t angle);
void CMD_ServoSweep(uint8_t id, uint8_t start, uint8_t end);
void CMD_ServoReset(void);
void CMD_ServoTest(uint8_t id);

/* MPU6050指令 */
void CMD_MPUInit(void);
void CMD_MPURead(void);
void CMD_MPUCalibrate(void);
void CMD_MPUEnableAuto(bool enable);
bool CMD_IsMPUAutoOutput(void);

/* 串口控制指令 */
void CMD_Pause(void);
void CMD_Resume(void);
bool CMD_IsPaused(void);

/* 机械臂控制指令 */
void CMD_ArmControl(int argc, char **argv);

/* PID调参 */
void CMD_PIDTune(char param, float value);

/* 按键控制 */
void CMD_KeySetFunction(int argc, char **argv);
void CMD_KeySetParamFunc(KeyID_t keyId, KeyFuncType_t type, float param1, float param2, const char* name);
void CMD_KeyInitDefault(void);

#ifdef __cplusplus
}
#endif

#endif /* __CMD_HANDLER_H__ */
