/**
  ******************************************************************************
  * @file    cmd_handler.c
  * @brief   串口指令控制实现 - 添加转向调试
  ******************************************************************************
  */

#include "cmd_handler.h"
#include "usart1_comm.h"
#include "servo.h"
#include "motor_ctrl.h"
#include "mpu6050_i2c2.h"
#include "wheel_ctrl.h"
#include "motion_planner.h"
#include "arm_control.h"
#include "arm_demo.h"       /* 机械臂演示 */
#include "key_control.h"    /* 按键控制 */
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include <stdbool.h>
#include <math.h>    /* for fabs */

/* 接收缓冲区 */
static char s_cmdBuf[CMD_BUF_SIZE];
static uint8_t s_cmdIndex = 0;

/* 调试标志 - 使用整数避免优化问题 */
static volatile uint8_t s_debugEncoder = 0;
static volatile uint8_t s_debugTurn = 0;
static volatile uint8_t s_debugMPU = 0;

/* MPU6050 PID 转向控制 */
static float s_targetYaw = 0;
static volatile uint8_t s_yawControl = 0;
static float s_yawKp = 3.0f;

void CMD_Init(void)
{
    s_cmdIndex = 0;
    s_debugEncoder = 0;
    s_debugTurn = 0;
    s_debugMPU = 0;
    s_yawControl = 0;
    
    Servo_Init();
    WheelCtrl_Init();
    MotionPlanner_Init();
    ArmDemo_Init();
    
    USART1_SendString("\r\n========================================\r\n");
    USART1_SendString("  ScrathCar Command System v1.0\r\n");
    USART1_SendString("========================================\r\n");
    USART1_SendString("Type 'h' for help\r\n> ");
}

/* MPU6050 PID 转向控制 - 实时更新 */
void CMD_UpdateYawControl(void)
{
    MPU6050_I2C2_FloatData_t mpuData;
    float currentYaw, error;
    int8_t turnSpeed;
    
    if (!s_yawControl) return;
    
    /* 读取 MPU6050 */
    if (!MPU6050_I2C2_ReadFloat(&mpuData)) return;
    
    /* 这里使用积分后的方位角，如果没有就用陀螺仪Z轴估计 */
    /* 简化：直接用陀螺仪Z轴积分，实际应该用DMP或融合 */
    static float yaw = 0;
    static uint32_t lastTime = 0;
    uint32_t now = HAL_GetTick();
    float dt = (now - lastTime) / 1000.0f;
    lastTime = now;
    
    if (dt > 0 && dt < 0.1f) {
        yaw += mpuData.gz * dt;  /* 积分得到方位角 */
    }
    currentYaw = yaw;
    
    /* 计算误差 */
    error = s_targetYaw - currentYaw;
    while (error > 180) error -= 360;
    while (error < -180) error += 360;
    
    /* 到位检查 */
    if (fabs(error) < 3.0f) {
        Motor_Stop();
        s_yawControl = 0;
        USART1_Printf("[YAW] Done! Target:%.1f Final:%.1f\r\n", s_targetYaw, currentYaw);
        return;
    }
    
    /* PID计算 */
    turnSpeed = (int8_t)(s_yawKp * error);
    if (turnSpeed > 30) turnSpeed = 30;
    if (turnSpeed < -30) turnSpeed = -30;
    if (turnSpeed > 0 && turnSpeed < 10) turnSpeed = 10;
    if (turnSpeed < 0 && turnSpeed > -10) turnSpeed = -10;
    
    /* 执行转向 */
    if (turnSpeed > 0) {
        Motor_TurnLeft(turnSpeed, TURN_MODE_INPLACE);
    } else {
        Motor_TurnRight(-turnSpeed, TURN_MODE_INPLACE);
    }
    
    /* 调试输出 */
    if (s_debugMPU && (HAL_GetTick() % 200 == 0)) {
        USART1_Printf("[YAW] tgt:%.1f cur:%.1f err:%.1f spd:%d\r\n",
                     s_targetYaw, currentYaw, error, turnSpeed);
    }
}

/* 调试输出 */
void CMD_DebugTask(void)
{
    static uint32_t lastTime = 0;
    uint32_t now = HAL_GetTick();
    
    if (now - lastTime < 200) return;
    lastTime = now;
    
    if (s_debugEncoder) {
        USART1_Printf("[ENC] L:%d R:%d\r\n", 
                     Encoder_GetLeft(), Encoder_GetRight());
    }
    
    if (s_debugTurn) {
        USART1_Printf("[TURN] L:%d R:%d\r\n",
                     Encoder_GetLeft(), Encoder_GetRight());
    }
}

void CMD_Process(void)
{
    uint8_t data;
    uint16_t count;
    
    /* 按键扫描 - 关键！ */
    Key_Scan();
    
    /* MPU6050 PID 转向控制 */
    CMD_UpdateYawControl();
    
    /* 轮询更新轮子控制 */
    WheelCtrl_Update();
    
    /* 机械臂演示更新 */
    ArmDemo_Update();
    
    /* 后台调试输出 */
    CMD_DebugTask();
    
    count = USART1_GetRxCount();
    
    while (count > 0) {
        if (USART1_ReadData(&data, 1) == 0) break;
        
        USART1_SendByte(data);
        
        if (data == '\r' || data == '\n') {
            if (s_cmdIndex > 0) {
                s_cmdBuf[s_cmdIndex] = '\0';
                USART1_SendString("\r\n");
                CMD_Parse(s_cmdBuf);
                s_cmdIndex = 0;
                USART1_SendString("> ");
            }
        } else if (data == '\b' || data == 0x7F) {
            if (s_cmdIndex > 0) {
                s_cmdIndex--;
                USART1_SendString(" \b");
            }
        } else if (s_cmdIndex < CMD_BUF_SIZE - 1) {
            if (isprint(data)) s_cmdBuf[s_cmdIndex++] = (char)data;
        }
        count--;
    }
}

void CMD_Parse(char *cmdLine)
{
    char *argv[CMD_MAX_ARGS];
    int argc = 0;
    char *token;
    char *cmd;
    
    token = strtok(cmdLine, " \t,");
    while (token != NULL && argc < CMD_MAX_ARGS) {
        argv[argc++] = token;
        token = strtok(NULL, " \t,");
    }
    
    if (argc == 0) return;
    cmd = argv[0];
    
    /* ========== 帮助 ========== */
    if (strcmp(cmd, "h") == 0 || strcmp(cmd, "help") == 0) {
        CMD_Help();
    }
    /* ========== 调试开关 ========== */
    else if (strcmp(cmd, "debugenc") == 0) {
        s_debugEncoder = s_debugEncoder ? 0 : 1;
        USART1_Printf("Encoder debug: %s\r\n", s_debugEncoder ? "ON" : "OFF");
    }
    else if (strcmp(cmd, "debugturn") == 0) {
        s_debugTurn = s_debugTurn ? 0 : 1;
        USART1_Printf("Turn debug: %s\r\n", s_debugTurn ? "ON" : "OFF");
    }
    else if (strcmp(cmd, "debugmpu") == 0) {
        s_debugMPU = s_debugMPU ? 0 : 1;
        USART1_Printf("MPU debug: %s\r\n", s_debugMPU ? "ON" : "OFF");
    }
    /* ========== MPU6050 PID 转向控制 ========== */
    else if (strcmp(cmd, "yaw") == 0 && argc >= 2) {
        s_targetYaw = atof(argv[1]);
        s_yawControl = 1;
        USART1_Printf("[YAW] Turning to %.1f degrees...\r\n", s_targetYaw);
    }
    else if (strcmp(cmd, "yawstop") == 0) {
        s_yawControl = 0;
        Motor_Stop();
        USART1_SendString("[YAW] Stopped\r\n");
    }
    else if (strcmp(cmd, "yawkp") == 0 && argc >= 2) {
        s_yawKp = atof(argv[1]);
        USART1_Printf("[YAW] Kp = %.2f\r\n", s_yawKp);
    }
    /* ========== 舵机 ========== */
    else if (strcmp(cmd, "sv") == 0 && argc >= 3) {
        uint8_t id = atoi(argv[1]);
        uint8_t angle = atoi(argv[2]);
        if (id < 4) {
            Servo_SetAngle((ServoID_t)id, angle);
            USART1_Printf("Servo %d = %d\r\n", id, angle);
        }
    }
    else if (strcmp(cmd, "sr") == 0) {
        Servo_ResetAll();
        USART1_SendString("Servos reset\r\n");
    }
    /* ========== 电机测试 ========== */
    else if (strcmp(cmd, "ml") == 0 && argc >= 2) {
        /* 单独测试左电机 */
        int8_t speed = atoi(argv[1]);
        Motor_SetRaw(speed, 0);
        USART1_Printf("Left motor: %d\r\n", speed);
    }
    else if (strcmp(cmd, "mr") == 0 && argc >= 2) {
        /* 单独测试右电机 */
        int8_t speed = atoi(argv[1]);
        Motor_SetRaw(0, speed);
        USART1_Printf("Right motor: %d\r\n", speed);
    }
    /* ========== 基础电机控制 ========== */
    else if (strcmp(cmd, "f") == 0) {
        int8_t speed = (argc >= 2) ? atoi(argv[1]) : 20;
        Motor_Forward(speed);
        USART1_Printf("Forward %d%%\r\n", speed);
    }
    else if (strcmp(cmd, "b") == 0) {
        int8_t speed = (argc >= 2) ? atoi(argv[1]) : 20;
        Motor_Backward(speed);
        USART1_Printf("Backward %d%%\r\n", speed);
    }
    else if (strcmp(cmd, "l") == 0) {
        int8_t speed = (argc >= 2) ? atoi(argv[1]) : 20;
        s_debugTurn = true;  /* 自动开启转向调试 */
        Motor_TurnLeft(speed, TURN_MODE_INPLACE);
        USART1_Printf("Left %d%% (debug ON)\r\n", speed);
    }
    else if (strcmp(cmd, "r") == 0) {
        int8_t speed = (argc >= 2) ? atoi(argv[1]) : 20;
        s_debugTurn = true;  /* 自动开启转向调试 */
        Motor_TurnRight(speed, TURN_MODE_INPLACE);
        USART1_Printf("Right %d%% (debug ON)\r\n", speed);
    }
    else if (strcmp(cmd, "s") == 0 || strcmp(cmd, "stop") == 0) {
        Motor_Stop();
        s_debugTurn = false;  /* 停止时关闭调试 */
        USART1_SendString("Stopped\r\n");
    }
    /* ========== 轮子控制 ========== */
    else if (strcmp(cmd, "wreset") == 0) {
        WheelCtrl_Reset();
        Encoder_Reset();
        USART1_SendString("Wheel reset\r\n");
    }
    /* 左轮单独转 */
    else if (strcmp(cmd, "wleft") == 0 && argc >= 2) {
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        WheelCtrl_LeftRev(atof(argv[1]), speed);
        USART1_Printf("Left wheel: %.2f rev\r\n", atof(argv[1]));
    }
    /* 右轮单独转 */
    else if (strcmp(cmd, "wright") == 0 && argc >= 2) {
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        WheelCtrl_RightRev(atof(argv[1]), speed);
        USART1_Printf("Right wheel: %.2f rev\r\n", atof(argv[1]));
    }
    else if (strcmp(cmd, "wboth") == 0 && argc >= 2) {
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        WheelCtrl_BothRev(atof(argv[1]), speed);
        USART1_Printf("Both: %.2f rev\r\n", atof(argv[1]));
    }
    else if (strcmp(cmd, "wturn") == 0 && argc >= 2) {
        /* 原地转圈测试 */
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        s_debugTurn = true;
        WheelCtrl_TurnRev(atof(argv[1]), speed);
        USART1_Printf("Turn: %.2f rev (debug ON)\r\n", atof(argv[1]));
    }
    else if (strcmp(cmd, "wmm") == 0 && argc >= 2) {
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        int32_t mm = atoi(argv[1]);
        if (mm >= 0) WheelCtrl_ForwardMM(mm, speed);
        else WheelCtrl_BackwardMM(-mm, speed);
    }
    else if (strcmp(cmd, "wstatus") == 0) {
        WheelCtrl_PrintStatus();
    }
    /* ========== Task Queue Turn Debug Commands ========== */
    else if (strcmp(cmd, "tleft") == 0 && argc >= 2) {
        /* Task queue left turn with debug */
        float angle = atof(argv[1]);
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        USART1_Printf("[Task] Turn LEFT %.1f deg, speed=%d\r\n", angle, speed);
        Task_Add(TASK_TURN_LEFT, angle, speed);
    }
    else if (strcmp(cmd, "tright") == 0 && argc >= 2) {
        /* Task queue right turn with debug */
        float angle = atof(argv[1]);
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        USART1_Printf("[Task] Turn RIGHT %.1f deg, speed=%d\r\n", angle, speed);
        Task_Add(TASK_TURN_RIGHT, angle, speed);
    }
    else if (strcmp(cmd, "tfwd") == 0 && argc >= 2) {
        /* Task queue forward with debug */
        float dist = atof(argv[1]);
        int8_t speed = (argc >= 3) ? atoi(argv[2]) : 20;
        USART1_Printf("[Task] Forward %.1f pulses, speed=%d\r\n", dist, speed);
        Task_Add(TASK_FORWARD, dist, speed);
    }
    else if (strcmp(cmd, "taskclr") == 0) {
        /* Clear all tasks */
        Task_Clear();
        Motor_Stop();
        USART1_SendString("[Task] All cleared\r\n");
    }
    /* ========== MPU6050 ========== */
    else if (strcmp(cmd, "mpuinit") == 0) {
        USART1_SendString(MPU6050_I2C2_Init() ? "[MPU] OK\r\n" : "[MPU] FAIL\r\n");
    }
    else if (strcmp(cmd, "mpu") == 0) {
        MPU6050_I2C2_PrintData();
    }
    /* ========== 编码器 ========== */
    else if (strcmp(cmd, "enc") == 0) {
        Encoder_PrintRaw();
    }
    else if (strcmp(cmd, "odo") == 0) {
        Odometer_Print();
    }
    /* ========== 机械臂 ========== */
    else if (strcmp(cmd, "arm") == 0 && argc >= 2) {
        if (strcmp(argv[1], "home") == 0) Arm_SetPresetPose(ARM_POSE_HOME);
        else if (strcmp(argv[1], "ready") == 0) Arm_SetPresetPose(ARM_POSE_READY);
        else if (strcmp(argv[1], "pick") == 0) Arm_SetPresetPose(ARM_POSE_PICK);
        else if (strcmp(argv[1], "place") == 0) Arm_SetPresetPose(ARM_POSE_PLACE);
        else if (strcmp(argv[1], "fold") == 0) Arm_SetPresetPose(ARM_POSE_FOLD);
        else USART1_SendString("arm home/ready/pick/place/fold\r\n");
    }
    /* ========== 机械臂单独关节控制 ========== */
    else if (strcmp(cmd, "base") == 0 && argc >= 2) {
        /* 底座旋转: base 0-180 (0=最左, 90=中间, 180=最右) */
        uint8_t angle = atoi(argv[1]);
        Arm_SetBase(angle);
        USART1_Printf("Base=%d\r\n", angle);
    }
    else if (strcmp(cmd, "big") == 0 && argc >= 2) {
        /* 大臂前后: big 0-180 (小=前/下, 大=后/上) */
        uint8_t angle = atoi(argv[1]);
        Arm_SetBig(angle);
        USART1_Printf("Big=%d\r\n", angle);
    }
    else if (strcmp(cmd, "small") == 0 && argc >= 2) {
        /* 小臂上下: small 0-180 (小=下, 大=上) */
        uint8_t angle = atoi(argv[1]);
        Arm_SetSmall(angle);
        USART1_Printf("Small=%d\r\n", angle);
    }
    else if (strcmp(cmd, "forward") == 0 && argc >= 2) {
        /* 往前伸: forward 0-100 (百分比) */
        uint8_t dist = atoi(argv[1]);
        Arm_MoveForward(dist);
        USART1_Printf("Forward %d%%\r\n", dist);
    }
    else if (strcmp(cmd, "backward") == 0 && argc >= 2) {
        /* 往后缩: backward 0-100 (百分比) */
        uint8_t dist = atoi(argv[1]);
        Arm_MoveBackward(dist);
        USART1_Printf("Backward %d%%\r\n", dist);
    }
    else if (strcmp(cmd, "height") == 0 && argc >= 2) {
        /* 调整高度: height -100 到 +100 (负=降低, 正=抬高) */
        int8_t h = atoi(argv[1]);
        Arm_MoveHeight(h);
        USART1_Printf("Height %d\r\n", h);
    }
    else if (strcmp(cmd, "grip") == 0) {
        /* 夹子: grip 0-180 (0=打开, 120=夹紧) 或 grip 切换 */
        if (argc >= 2) {
            if (strcmp(argv[1], "open") == 0) {
                Arm_GripOpen();
                USART1_SendString("[Grip] Opened\r\n");
            } else if (strcmp(argv[1], "close") == 0) {
                Arm_GripClose();
                USART1_SendString("[Grip] Closed\r\n");
            } else if (strcmp(argv[1], "toggle") == 0) {
                Arm_GripToggle();
                USART1_SendString("[Grip] Toggled\r\n");
            } else {
                Arm_SetGrip(atoi(argv[1]));
            }
        } else {
            Arm_GripToggle();
            USART1_SendString("[Grip] Toggled\r\n");
        }
    }
    /* ========== 机械臂演示 ========== */
    else if (strcmp(cmd, "demo") == 0 && argc >= 2) {
        if (strcmp(argv[1], "pick") == 0) {
            ArmDemo_StartPick();
        }
        else if (strcmp(argv[1], "place") == 0) {
            ArmDemo_StartPlace();
        }
        else if (strcmp(argv[1], "full") == 0) {
            ArmDemo_StartFull();
        }
        else {
            USART1_SendString("Usage: demo pick/place/full\r\n");
        }
    }
    else if (strcmp(cmd, "stop") == 0) {
        ArmDemo_Stop();
        USART1_SendString("[Demo] Stopped\r\n");
    }
    /* ========== 未知 ========== */
    else {
        USART1_Printf("Unknown: %s\r\n", cmd);
    }
}

void CMD_Help(void)
{
    USART1_SendString("\r\n========== Commands ==========\r\n");
    USART1_SendString("[Debug]\r\n");
    USART1_SendString("  debugenc   - Toggle encoder output (200ms)\r\n");
    USART1_SendString("  debugturn  - Toggle turn debug\r\n");
    USART1_SendString("  debugmpu   - Toggle MPU debug\r\n");
    USART1_SendString("\r\n[MPU6050 PID Yaw Control]\r\n");
    USART1_SendString("  yaw angle  - Turn to angle using MPU6050 PID\r\n");
    USART1_SendString("  yawstop    - Stop yaw control\r\n");
    USART1_SendString("  yawkp val  - Set PID Kp (default: 3.0)\r\n");
    USART1_SendString("\r\n[Motor Test]\r\n");
    USART1_SendString("  ml spd     - Left motor only (-99 to +99)\r\n");
    USART1_SendString("  mr spd     - Right motor only\r\n");
    USART1_SendString("  f/b/l/r [spd], s/stop\r\n");
    USART1_SendString("\r\n[Wheel]\r\n");
    USART1_SendString("  wreset     - Reset encoder\r\n");
    USART1_SendString("  wleft r [spd]  - Left wheel N rev (def:20)\r\n");
    USART1_SendString("  wright r [spd] - Right wheel N rev (def:20)\r\n");
    USART1_SendString("  wboth r [spd]  - Both wheels (def:20)\r\n");
    USART1_SendString("  wturn r [spd]  - Turn N rev (def:20)\r\n");
    USART1_SendString("  wmm mm [spd]   - Move mm (def:20)\r\n");
    USART1_SendString("  wstatus    - Show status\r\n");
    USART1_SendString("\r\n[Task Queue Turn Debug]\r\n");
    USART1_SendString("  tleft ang [spd] - Turn left using Task queue\r\n");
    USART1_SendString("  tright ang [spd]- Turn right using Task queue\r\n");
    USART1_SendString("  tfwd dist [spd] - Forward using Task queue\r\n");
    USART1_SendString("  taskclr         - Clear all tasks\r\n");
    USART1_SendString("\r\n[Key] Any key = Round-Trip Mission\r\n");
    USART1_SendString("      Fwd15->R90->Pick->R90->Fwd15->Back15->L90->Place->L90->Back15\r\n");
    USART1_SendString("      Uses MPU6050 for heading calibration\r\n");
    USART1_SendString("[Servo] sv id ang, sr\r\n");
    USART1_SendString("[Arm Control]\r\n");
    USART1_SendString("  arm home/ready/pick/place/fold - Preset pose\r\n");
    USART1_SendString("  grip open/close/toggle    - Gripper control\r\n");
    USART1_SendString("  base ang    - Base rotation 0-180 (90=center)\r\n");
    USART1_SendString("  big ang     - Big arm 0-180\r\n");
    USART1_SendString("  small ang   - Small arm 0-180\r\n");
    USART1_SendString("  forward pct - Forward reach 0-100%%\r\n");
    USART1_SendString("  backward pct- Backward reach 0-100%%\r\n");
    USART1_SendString("  height val  - Height adjust -100 to +100\r\n");
    USART1_SendString("  grip [ang]  - Gripper angle 0-180\r\n");
    USART1_SendString("\r\n[Arm Demo]\r\n");
    USART1_SendString("  demo pick   - Pick object demo\r\n");
    USART1_SendString("  demo place  - Place object demo\r\n");
    USART1_SendString("  demo full   - Full pick and place\r\n");
    USART1_SendString("  stop        - Stop demo\r\n");
    USART1_SendString("[MPU] mpuinit, mpu\r\n");
    USART1_SendString("[Enc] enc, odo\r\n");
    USART1_SendString("==============================\r\n");
}
