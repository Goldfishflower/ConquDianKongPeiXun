/**
  ******************************************************************************
  * @file    freertos_user_config.h
  * @brief   FreeRTOS 用户自定义配置补充
  ******************************************************************************
  */

#ifndef __FREERTOS_USER_CONFIG_H__
#define __FREERTOS_USER_CONFIG_H__

/* 确保包含 CubeMX 生成的 FreeRTOSConfig.h */
#include "FreeRTOSConfig.h"

/* ===================== 用户自定义配置 ===================== */

/* 启用运行时统计 (可选) */
#define configGENERATE_RUN_TIME_STATS           0
#define configUSE_TRACE_FACILITY                1

/* 启用互斥量的优先级继承 */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1

/* 任务通知 - 更轻量级的同步 */
#define configUSE_TASK_NOTIFICATIONS            1

/* 堆溢出检测 */
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1

/* ===================== 钩子函数声明 ===================== */

#ifdef __cplusplus
extern "C" {
#endif

/* 堆溢出钩子 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName);

/* Malloc失败钩子 */
void vApplicationMallocFailedHook(void);

/* 空闲钩子 */
void vApplicationIdleHook(void);

/* Tick钩子 */
void vApplicationTickHook(void);

#ifdef __cplusplus
}
#endif

#endif /* __FREERTOS_USER_CONFIG_H__ */
