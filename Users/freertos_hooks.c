/**
  ******************************************************************************
  * @file    freertos_hooks.c
  * @brief   FreeRTOS 钩子函数实现
  ******************************************************************************
  */

#include "cmsis_os.h"
#include "usart1_comm.h"

/**
  * @brief  堆溢出钩子 - 任务栈溢出时调用
  */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    
    USART1_SendString("\r\n[FATAL] Stack overflow: ");
    USART1_SendString(pcTaskName);
    USART1_SendString("\r\n");
    
    /* Dead loop or reset */
    for(;;);
}

/**
  * @brief  Malloc失败钩子
  */
void vApplicationMallocFailedHook(void)
{
    USART1_SendString("\r\n[FATAL] Malloc failed!\r\n");
    for(;;);
}

/**
  * @brief  空闲钩子 - 空闲任务每次循环调用
  */
void vApplicationIdleHook(void)
{
    /* Feed WDT or enter low power mode */
}

/**
  * @brief  Tick钩子 - 每个Tick调用 (configUSE_TICK_HOOK=1时)
  */
void vApplicationTickHook(void)
{
    /* Time sensitive operations */
}
