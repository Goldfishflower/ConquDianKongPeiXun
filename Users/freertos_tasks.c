/**
  ******************************************************************************
  * @file    freertos_tasks.c
  * @brief   FreeRTOS 任务实现 - 完整版含机械臂和按键序列
  ******************************************************************************
  */

#include "freertos_tasks.h"
#include "main.h"
#include "usart1_comm.h"
#include "cmd_handler.h"
#include "arm_control.h"
#include "key_control.h"
#include "wheel_ctrl.h"
#include "motion_planner.h"
#include <stdio.h>

/* 任务句柄 */
osThreadId_t g_cmdTaskHandle = NULL;

/* 初始化按键功能 */
static void Init_AllKeysAutoSequence(void)
{
    int i;
    
    Key_Init();
    
    /* 所有5个按键都设置为往返任务 */
    for (i = 0; i < KEY_NUM; i++) {
        Key_SetParamFunction((KeyID_t)i, KEY_FUNC_AUTO_SEQUENCE, 0, 0);
        Key_SetFuncName((KeyID_t)i, "RoundTrip");
    }
    
    USART1_SendString("[KEY] All keys set to ROUND-TRIP MISSION\r\n");
    USART1_SendString("      Press any key to run:\r\n");
    USART1_SendString("      Fwd15->R90->Pick->R90->Fwd15->Back15->L90->Place->L90->Back15\r\n");
}

/* 命令处理任务 */
void SimpleCmd_Task(void *argument)
{
    (void)argument;
    
    osDelay(pdMS_TO_TICKS(100));
    
    /* 初始化机械臂（夹子默认打开） */
    Arm_Init();
    
    /* 初始化命令处理器 */
    CMD_Init();
    
    /* 初始化按键为自动序列模式 */
    Init_AllKeysAutoSequence();
    
    for(;;) {
        osDelay(pdMS_TO_TICKS(10));
        CMD_Process();
    }
}

/**
  * @brief  轮子控制任务 - 1ms周期更新
  */
void MotorControl_Task(void *argument)
{
    (void)argument;
    
    for(;;) {
        osDelay(pdMS_TO_TICKS(1));
        WheelCtrl_Update();
        MotionPlanner_Update();  /* 更新任务队列 */
    }
}

/**
  * @brief  创建所有任务
  */
void Tasks_CreateAll(void)
{
    /* 命令处理任务 */
    const osThreadAttr_t cmd_attr = { 
        .name = "Cmd", 
        .priority = osPriorityNormal, 
        .stack_size = 1024 
    };
    g_cmdTaskHandle = osThreadNew(SimpleCmd_Task, NULL, &cmd_attr);
    
    /* 轮子控制任务 - 高优先级 */
    const osThreadAttr_t motor_attr = { 
        .name = "Motor", 
        .priority = osPriorityAboveNormal, 
        .stack_size = 512 
    };
    osThreadNew(MotorControl_Task, NULL, &motor_attr);
}
