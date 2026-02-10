/**
  ******************************************************************************
  * @file    freertos_tasks.h
  * @brief   FreeRTOS 任务配置和声明 - 最小化版本
  ******************************************************************************
  */

#ifndef __FREERTOS_TASKS_H__
#define __FREERTOS_TASKS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "cmsis_os.h"
#include <stdbool.h>
#include <stdint.h>

/* 任务创建 */
void Tasks_CreateAll(void);

/* 具体任务函数 */
void SimpleCmd_Task(void *argument);
void MotorControl_Task(void *argument);  /* 轮子控制任务 */

#ifdef __cplusplus
}
#endif

#endif /* __FREERTOS_TASKS_H__ */
