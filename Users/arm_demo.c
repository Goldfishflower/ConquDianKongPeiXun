/**
  ******************************************************************************
  * @file    arm_demo.c
  * @brief   机械臂夹取演示程序 - 串口命令控制
  *          命令列表:
  *          - arm init     : 初始化机械臂
  *          - arm home     : 回家位置
  *          - arm ready    : 准备位置
  *          - arm pick     : 夹取位置
  *          - arm place    : 放置位置
  *          - arm fold     : 折叠位置
  *          - grip open    : 打开夹爪
  *          - grip close   : 关闭夹爪
  *          - grip toggle  : 切换夹爪状态
  *          - demo pick    : 执行夹取演示
  *          - demo place   : 执行放置演示
  *          - demo full    : 完整夹取流程
  ******************************************************************************
  */

#include "arm_demo.h"
#include "arm_control.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdlib.h>

/* 夹取流程状态 */
typedef enum {
    DEMO_IDLE = 0,
    DEMO_MOVE_TO_PICK,      /* 移动到夹取位置 */
    DEMO_WAIT_PICK_POSE,    /* 等待到位 */
    DEMO_OPEN_GRIP,         /* 打开夹爪 */
    DEMO_WAIT_OPEN,         /* 等待打开 */
    DEMO_LOWER_ARM,         /* 下降 */
    DEMO_WAIT_LOWER,        /* 等待下降 */
    DEMO_CLOSE_GRIP,        /* 夹紧 */
    DEMO_WAIT_CLOSE,        /* 等待夹紧 */
    DEMO_LIFT_ARM,          /* 抬起 */
    DEMO_WAIT_LIFT,         /* 等待抬起 */
    DEMO_MOVE_TO_PLACE,     /* 移动到放置位置 */
    DEMO_WAIT_PLACE_POSE,   /* 等待到位 */
    DEMO_LOWER_TO_PLACE,    /* 下降放置 */
    DEMO_WAIT_LOWER_PLACE,  /* 等待下降 */
    DEMO_RELEASE,           /* 松开 */
    DEMO_WAIT_RELEASE,      /* 等待松开 */
    DEMO_RAISE_ARM,         /* 抬起 */
    DEMO_WAIT_RAISE,        /* 等待抬起 */
    DEMO_DONE               /* 完成 */
} DemoState_t;

/* 夹取模式 */
typedef enum {
    PICK_MODE_NORMAL = 0,   /* 普通物体 */
    PICK_MODE_A4,           /* A4纸专用模式 */
} PickMode_t;

static DemoState_t s_demoState = DEMO_IDLE;
static uint32_t s_demoWaitStart = 0;
static uint32_t s_demoWaitTime = 0;
static bool s_demoRunning = false;
static PickMode_t s_pickMode = PICK_MODE_NORMAL;  /* 当前夹取模式 */

/* 等待函数 */
static void Demo_StartWait(uint32_t ms)
{
    s_demoWaitStart = HAL_GetTick();
    s_demoWaitTime = ms;
}

static bool Demo_IsWaitDone(void)
{
    return (HAL_GetTick() - s_demoWaitStart >= s_demoWaitTime);
}

/* 初始化机械臂 */
void ArmDemo_Init(void)
{
    s_demoState = DEMO_IDLE;
    s_demoRunning = false;
    s_pickMode = PICK_MODE_NORMAL;
    USART1_SendString("\r\n========================================\r\n");
    USART1_SendString("     Mechanical Arm Demo Ready\r\n");
    USART1_SendString("========================================\r\n");
    USART1_SendString("Commands:\r\n");
    USART1_SendString("  arm init/home/ready/pick/place/fold\r\n");
    USART1_SendString("  grip open/close/toggle\r\n");
    USART1_SendString("  demo pick/place/full/a4\r\n");
    USART1_SendString("  stop           - Stop demo\r\n");
    USART1_SendString("========================================\r\n");
}

/* 处理命令 */
void ArmDemo_ProcessCommand(char *cmd)
{
    char *argv[4];
    int argc = 0;
    char *token;
    
    /* 解析参数 */
    token = strtok(cmd, " \t");
    while (token != NULL && argc < 4) {
        argv[argc++] = token;
        token = strtok(NULL, " \t");
    }
    
    if (argc < 2) return;
    
    /* arm 命令 */
    if (strcmp(argv[0], "arm") == 0) {
        if (strcmp(argv[1], "init") == 0 || strcmp(argv[1], "home") == 0) {
            Arm_SetPresetPose(ARM_POSE_HOME);
            USART1_SendString("[Arm] Home position\r\n");
        }
        else if (strcmp(argv[1], "ready") == 0) {
            Arm_SetPresetPose(ARM_POSE_READY);
            USART1_SendString("[Arm] Ready position\r\n");
        }
        else if (strcmp(argv[1], "pick") == 0) {
            Arm_SetPresetPose(ARM_POSE_PICK);
            USART1_SendString("[Arm] Pick position\r\n");
        }
        else if (strcmp(argv[1], "place") == 0) {
            Arm_SetPresetPose(ARM_POSE_PLACE);
            USART1_SendString("[Arm] Place position\r\n");
        }
        else if (strcmp(argv[1], "fold") == 0) {
            Arm_SetPresetPose(ARM_POSE_FOLD);
            USART1_SendString("[Arm] Fold position\r\n");
        }
    }
    /* grip 命令 */
    else if (strcmp(argv[0], "grip") == 0) {
        if (strcmp(argv[1], "open") == 0) {
            Arm_GripOpen();
            USART1_SendString("[Grip] Opened\r\n");
        }
        else if (strcmp(argv[1], "close") == 0) {
            Arm_GripClose();
            USART1_SendString("[Grip] Closed\r\n");
        }
        else if (strcmp(argv[1], "toggle") == 0) {
            Arm_GripToggle();
            USART1_SendString("[Grip] Toggled\r\n");
        }
    }
    /* demo 命令 */
    else if (strcmp(argv[0], "demo") == 0) {
        if (strcmp(argv[1], "pick") == 0) {
            s_pickMode = PICK_MODE_NORMAL;
            ArmDemo_StartPick();
        }
        else if (strcmp(argv[1], "a4") == 0) {
            s_pickMode = PICK_MODE_A4;
            ArmDemo_StartPick();
            USART1_SendString("[Demo] A4 paper pick mode\r\n");
        }
        else if (strcmp(argv[1], "place") == 0) {
            ArmDemo_StartPlace();
        }
        else if (strcmp(argv[1], "full") == 0) {
            s_pickMode = PICK_MODE_NORMAL;
            ArmDemo_StartFull();
        }
    }
    /* stop 命令 */
    else if (strcmp(argv[0], "stop") == 0) {
        ArmDemo_Stop();
        USART1_SendString("[Demo] Stopped\r\n");
    }
}

/* 开始夹取演示 */
void ArmDemo_StartPick(void)
{
    s_demoState = DEMO_MOVE_TO_PICK;
    s_demoRunning = true;
    USART1_SendString("\r\n[Demo Pick] Starting...\r\n");
}

/* 开始放置演示 */
void ArmDemo_StartPlace(void)
{
    s_demoState = DEMO_MOVE_TO_PLACE;
    s_demoRunning = true;
    USART1_SendString("\r\n[Demo Place] Starting...\r\n");
}

/* 开始完整流程 */
void ArmDemo_StartFull(void)
{
    s_demoState = DEMO_MOVE_TO_PICK;
    s_demoRunning = true;
    USART1_SendString("\r\n[Demo Full] Pick and Place sequence...\r\n");
}

/* 停止演示 */
void ArmDemo_Stop(void)
{
    s_demoRunning = false;
    s_demoState = DEMO_IDLE;
}

/* 更新演示状态机 - 需要在主循环中定期调用 */
void ArmDemo_Update(void)
{
    if (!s_demoRunning) return;
    
    switch (s_demoState) {
        /* ========== 夹取流程 ========== */
        case DEMO_MOVE_TO_PICK:
            Arm_SetPresetPose(ARM_POSE_PICK);
            Demo_StartWait(800);
            s_demoState = DEMO_WAIT_PICK_POSE;
            USART1_SendString("[Demo] 1/6 Move to pick position\r\n");
            break;
            
        case DEMO_WAIT_PICK_POSE:
            if (Demo_IsWaitDone()) {
                Arm_GripOpen();
                Demo_StartWait(300);
                s_demoState = DEMO_WAIT_OPEN;
                USART1_SendString("[Demo] 2/6 Open gripper\r\n");
            }
            break;
            
        case DEMO_WAIT_OPEN:
            if (Demo_IsWaitDone()) {
                /* 稍微下降 - 用forward命令实现 */
                Arm_MoveForward(85);  /* 下降一点 */
                Demo_StartWait(500);
                s_demoState = DEMO_WAIT_LOWER;
                USART1_SendString("[Demo] 3/6 Lower arm\r\n");
            }
            break;
            
        case DEMO_WAIT_LOWER:
            if (Demo_IsWaitDone()) {
                Arm_GripClose();
                Demo_StartWait(500);
                s_demoState = DEMO_WAIT_CLOSE;
                USART1_SendString("[Demo] 4/6 Close gripper\r\n");
            }
            break;
            
        case DEMO_WAIT_CLOSE:
            if (Demo_IsWaitDone()) {
                Arm_SetPresetPose(ARM_POSE_READY);  /* 抬起 */
                Demo_StartWait(500);
                s_demoState = DEMO_WAIT_LIFT;
                USART1_SendString("[Demo] 5/6 Lift arm\r\n");
            }
            break;
            
        case DEMO_WAIT_LIFT:
            if (Demo_IsWaitDone()) {
                /* 夹取完成，如果是完整流程则继续放置 */
                USART1_SendString("[Demo] 6/6 Pick done!\r\n");
                s_demoState = DEMO_MOVE_TO_PLACE;  /* 继续放置流程 */
            }
            break;
            
        /* ========== 放置流程 ========== */
        case DEMO_MOVE_TO_PLACE:
            Arm_SetPresetPose(ARM_POSE_PLACE);
            Demo_StartWait(800);
            s_demoState = DEMO_WAIT_PLACE_POSE;
            USART1_SendString("[Demo] 1/5 Move to place position\r\n");
            break;
            
        case DEMO_WAIT_PLACE_POSE:
            if (Demo_IsWaitDone()) {
                /* 下降放置 */
                Arm_MoveForward(85);
                Demo_StartWait(500);
                s_demoState = DEMO_WAIT_LOWER_PLACE;
                USART1_SendString("[Demo] 2/5 Lower to place\r\n");
            }
            break;
            
        case DEMO_WAIT_LOWER_PLACE:
            if (Demo_IsWaitDone()) {
                Arm_GripOpen();
                Demo_StartWait(300);
                s_demoState = DEMO_WAIT_RELEASE;
                USART1_SendString("[Demo] 3/5 Release object\r\n");
            }
            break;
            
        case DEMO_WAIT_RELEASE:
            if (Demo_IsWaitDone()) {
                Arm_SetPresetPose(ARM_POSE_READY);
                Demo_StartWait(500);
                s_demoState = DEMO_WAIT_RAISE;
                USART1_SendString("[Demo] 4/5 Raise arm\r\n");
            }
            break;
            
        case DEMO_WAIT_RAISE:
            if (Demo_IsWaitDone()) {
                USART1_SendString("[Demo] 5/5 Place done!\r\n");
                USART1_SendString("[Demo Full] Complete!\r\n");
                s_demoState = DEMO_DONE;
            }
            break;
            
        case DEMO_DONE:
            s_demoRunning = false;
            s_demoState = DEMO_IDLE;
            break;
            
        default:
            s_demoState = DEMO_IDLE;
            break;
    }
}

/* 检查演示是否运行中 */
bool ArmDemo_IsRunning(void)
{
    return s_demoRunning;
}
