/**
  ******************************************************************************
  * @file    motion_planner.c
  * @brief   运动规划与里程计算实现
  *          实现编码器读取、里程计算、方位跟踪、任务序列执行
  ******************************************************************************
  */

#include "motion_planner.h"
#include "pid_controller.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include "arm_control.h"  /* for Arm_SetPresetPose, Arm_GripClose/Open */
#include <math.h>
#include <string.h>
#include <stdlib.h>  /* for abs() */

/* 全局变量 */
static Odometer_t s_odometer = {0};
static EncoderData_t s_lastEncoder = {0};
static TaskQueue_t s_taskQueue = {0};
static float s_yawOffset = 0;           /* 方位零偏 */
static uint32_t s_lastUpdateTime = 0;

/* 里程实时显示开关 */
volatile bool g_odometerAutoDisplay = false;
static uint32_t s_lastOdoDisplayTime = 0;

/* 注意：右轮编码器溢出处理变量现在放在 Encoder_GetRight 函数内部 */

/* 当前任务执行状态 */
static struct {
    float targetDistance;       /* 目标距离 mm */
    float targetAngle;          /* 目标角度 ° */
    float startDistance;        /* 起始里程 mm */
    float startYaw;             /* 起始方位 ° */
    int32_t startLeft;          /* 起始左轮编码器 */
    int32_t startRight;         /* 起始右轮编码器 */
    uint32_t delayStartTick;    /* 延时开始时刻 */
    bool isActive;
} s_currentTask = {0};

/**
  * @brief  初始化运动规划器
  * @param  无
  * @retval 无
  */
void MotionPlanner_Init(void)
{
    /* 启动编码器定时器 */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);  /* 左轮编码器 */
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);  /* 右轮编码器 */
    
    /* 复位编码器 - 设置初始值并从零开始计数 */
    Encoder_Reset();
    
    /* 复位里程计 */
    memset(&s_odometer, 0, sizeof(s_odometer));
    
    /* 复位任务队列 */
    memset(&s_taskQueue, 0, sizeof(s_taskQueue));
    memset(&s_currentTask, 0, sizeof(s_currentTask));
    
    /* 复位方位 */
    s_yawOffset = 0;
    s_lastUpdateTime = HAL_GetTick();
    
    /* 初始化PID控制器 */
    PID_Init();
    
    USART1_SendString("[Motion] Init done\r\n");
    USART1_Printf("  Wheel=%.0fmm(r=2cm), Track=%.0fmm(13cm)\r\n", 
                  WHEEL_DIAMETER_MM, WHEEL_TRACK_MM);
    USART1_Printf("  Gear 1:%.0f, Mag%d lines, x4=%d cnt/rev\r\n", 
                  GEAR_RATIO, ENCODER_PPR, COUNTS_PER_REV);
    USART1_Printf("  mm/count=%.4f, mm/rev=%.2f\r\n", 
                  MM_PER_PULSE, 3.14159f * WHEEL_DIAMETER_MM);
    
    /* 测试编码器 */
    osDelay(10);
    USART1_Printf("  Enc test: L=%d, R=%d\r\n", 
                  Encoder_GetLeft(), Encoder_GetRight());
}

/**
  * @brief  复位运动规划器
  * @param  无
  * @retval 无
  */
void MotionPlanner_Reset(void)
{
    Encoder_Reset();
    memset(&s_odometer, 0, sizeof(s_odometer));
    memset(&s_lastEncoder, 0, sizeof(s_lastEncoder));
    Task_Clear();
    s_yawOffset = 0;
    USART1_SendString("[Motion] Reset\r\n");
}

/* ===================== 编码器操作 ===================== */

/**
  * @brief  读取编码器数据 (带16位溢出处理，右轮以32768为相对零点)
  * @param  data: 编码器数据结构体指针
  * @retval 无
  */
void Encoder_Read(EncoderData_t *data)
{
    int32_t leftNow;
    uint16_t rightRaw;
    int32_t rightRelative;  /* 相对32768的值 */
    
    if (data == NULL) return;
    
    /* 读取定时器计数 */
    leftNow = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    rightRaw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    
    /* TIM3: 计算相对于32768的值 (32768作为软件零点) */
    rightRelative = (int32_t)(int16_t)(rightRaw - 32768);
    
    /* 计算增量 */
    data->leftDelta = leftNow - s_lastEncoder.leftCount;
    data->rightDelta = rightRelative - s_lastEncoder.rightCount;
    
    /* TIM2 32位溢出处理 */
    if (data->leftDelta > 2000000000) data->leftDelta -= 4294967296;
    if (data->leftDelta < -2000000000) data->leftDelta += 4294967296;
    
    data->leftCount = leftNow;
    data->rightCount = rightRelative;  /* 保存相对值 */
    
    /* 保存当前值 */
    s_lastEncoder.leftCount = leftNow;
    s_lastEncoder.rightCount = rightRelative;
}

/**
  * @brief  获取左轮编码器值
  * @param  无
  * @retval 编码器计数
  */
int32_t Encoder_GetLeft(void)
{
    return (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
}

/**
  * @brief  获取右轮编码器值 (带16位溢出处理，以32768为相对零点)
  * @param  无
  * @retval 编码器计数 (有符号32位，0=初始位置)
  */
/* 右轮编码器读取 - 使用相对差值避免溢出bug */
static int32_t s_rightBase = 0;
static uint16_t s_rightLastRaw = 0;

int32_t Encoder_GetRight(void)
{
    uint16_t currRaw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    
    /* 简单的溢出处理：16位差值自动处理65535->0的跳变 */
    int16_t diff = (int16_t)(currRaw - s_rightLastRaw);
    s_rightBase += diff;
    s_rightLastRaw = currRaw;
    
    return s_rightBase;
}

/**
  * @brief  复位编码器计数 (以当前位置为新的零点)
  * @param  无
  * @retval 无
  */
void Encoder_Reset(void)
{
    /* 复位TIM2 (32位) */
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    
    /* 复位TIM3 (16位) - 清零并同步基准值 */
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    s_rightBase = 0;
    s_rightLastRaw = 0;
    
    /* 清零软件状态 */
    memset(&s_lastEncoder, 0, sizeof(s_lastEncoder));
}

/**
  * @brief  打印编码器原始数据 (调试用)
  * @param  无
  * @retval 无
  */
void Encoder_PrintRaw(void)
{
    int32_t left = Encoder_GetLeft();
    int32_t right = Encoder_GetRight();
    uint16_t rightRaw = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    float leftCM = left * MM_PER_PULSE / 10.0f;
    float rightCM = right * MM_PER_PULSE / 10.0f;
    
    USART1_SendString("\r\n========== Encoder Data ==========\r\n");
    USART1_Printf("L count: %d (%.2f cm)\r\n", left, leftCM);
    USART1_Printf("R count: %d (raw:%u) (%.2f cm)\r\n", right, rightRaw, rightCM);
    USART1_Printf("Diff: %d (%.2f cm)\r\n", left - right, (leftCM - rightCM));
    USART1_SendString("================================\r\n");
}

/* ===================== 里程计算 ===================== */

/**
  * @brief  更新里程数据 (需定期调用)
  * @param  无
  * @retval 无
  */
void Odometer_Update(void)
{
    EncoderData_t enc;
    float leftDeltaMM, rightDeltaMM;
    float deltaDistance, deltaTheta;
    uint32_t now = HAL_GetTick();
    float dt = (now - s_lastUpdateTime) / 1000.0f;  /* 秒 */
    
    /* 读取编码器 */
    Encoder_Read(&enc);
    
    /* 计算左右轮移动距离 mm */
    leftDeltaMM = enc.leftDelta * MM_PER_PULSE;
    rightDeltaMM = enc.rightDelta * MM_PER_PULSE;
    
    /* 计算平均移动距离 */
    deltaDistance = (leftDeltaMM + rightDeltaMM) / 2.0f;
    
    /* 计算角度变化 (弧度) */
    deltaTheta = (rightDeltaMM - leftDeltaMM) / WHEEL_TRACK_MM;
    
    /* 更新总里程 */
    s_odometer.leftDistance += leftDeltaMM;
    s_odometer.rightDistance += rightDeltaMM;
    s_odometer.totalDistance += fabs(deltaDistance);
    s_odometer.deltaDistance = deltaDistance;
    
    /* 更新坐标 (如果移动了) */
    if (fabs(deltaDistance) > 0.1f) {
        float thetaRad = s_odometer.currentYaw * 3.14159f / 180.0f;
        s_odometer.currentX += deltaDistance * cosf(thetaRad);
        s_odometer.currentY += deltaDistance * sinf(thetaRad);
    }
    
    /* 更新方位角 */
    s_odometer.currentYaw += deltaTheta * 180.0f / 3.14159f;
    /* 限制在0-360度 */
    while (s_odometer.currentYaw >= 360.0f) s_odometer.currentYaw -= 360.0f;
    while (s_odometer.currentYaw < 0.0f) s_odometer.currentYaw += 360.0f;
    
    /* 计算速度 */
    if (dt > 0) {
        s_odometer.velocity = deltaDistance / dt;
        s_odometer.angularVelocity = (deltaTheta * 180.0f / 3.14159f) / dt;
    }
    
    s_lastUpdateTime = now;
}

/**
  * @brief  获取里程数据
  * @param  odo: 里程数据结构体指针
  * @retval 无
  */
void Odometer_Get(Odometer_t *odo)
{
    if (odo != NULL) {
        memcpy(odo, &s_odometer, sizeof(Odometer_t));
    }
}

/**
  * @brief  打印里程信息
  * @param  无
  * @retval 无
  */
void Odometer_Print(void)
{
    USART1_SendString("\r\n========== Odometer ==========\r\n");
    USART1_Printf("Total: %.1f cm\r\n", s_odometer.totalDistance / 10.0f);
    USART1_Printf("L: %.1f cm, R: %.1f cm\r\n", 
                  s_odometer.leftDistance / 10.0f, s_odometer.rightDistance / 10.0f);
    USART1_Printf("Pos: X=%.1f cm, Y=%.1f cm\r\n",
                  s_odometer.currentX / 10.0f, s_odometer.currentY / 10.0f);
    USART1_Printf("Yaw: %.1f deg (0=North)\r\n", s_odometer.currentYaw);
    USART1_Printf("Speed: %.1f cm/s, YawRate: %.1f deg/s\r\n",
                  s_odometer.velocity / 10.0f, s_odometer.angularVelocity);
    USART1_SendString("==============================\r\n");
}

/* ===================== 方位计算 ===================== */

/**
  * @brief  更新方位角 (融合陀螺仪)
  * @param  gyroZ: Z轴陀螺仪读数 °/s
  * @retval 无
  */
void Heading_Update(float gyroZ)
{
    /* 零偏校正 */
    if (fabs(gyroZ) < YAW_DRIFT_THRESHOLD) {
        gyroZ = 0;
    }
    
    /* 积分计算方位 */
    s_odometer.currentYaw += gyroZ * 0.01f;  /* 假设10ms调用一次 */
    
    /* 限制在0-360度 */
    while (s_odometer.currentYaw >= 360.0f) s_odometer.currentYaw -= 360.0f;
    while (s_odometer.currentYaw < 0.0f) s_odometer.currentYaw += 360.0f;
}

/**
  * @brief  获取当前方位
  * @param  无
  * @retval 方位角 °
  */
float Heading_Get(void)
{
    return s_odometer.currentYaw;
}

/**
  * @brief  复位方位
  * @param  无
  * @retval 无
  */
void Heading_Reset(void)
{
    s_odometer.currentYaw = 0;
}

/* ===================== 任务系统 ===================== */

/**
  * @brief  添加单个任务到队列
  * @param  type: 任务类型
  * @param  value: 任务参数
  * @param  speed: 速度
  * @retval true:成功 false:队列满
  */
bool Task_Add(TaskType_t type, float value, uint8_t speed)
{
    if (s_taskQueue.count >= MAX_TASKS) {
        return false;
    }
    
    s_taskQueue.tasks[s_taskQueue.tail].type = type;
    s_taskQueue.tasks[s_taskQueue.tail].value = value;
    s_taskQueue.tasks[s_taskQueue.tail].speed = speed;
    
    s_taskQueue.tail = (s_taskQueue.tail + 1) % MAX_TASKS;
    s_taskQueue.count++;
    
    return true;
}

/**
  * @brief  添加任务序列
  * @param  sequence: 任务数组
  * @param  count: 任务数量
  * @retval true:成功 false:队列满
  */
bool Task_AddSequence(MotionTask_t *sequence, uint8_t count)
{
    uint8_t i;
    
    if (sequence == NULL || count == 0) return false;
    if (s_taskQueue.count + count > MAX_TASKS) return false;
    
    for (i = 0; i < count; i++) {
        if (!Task_Add(sequence[i].type, sequence[i].value, sequence[i].speed)) {
            return false;
        }
    }
    
    return true;
}

/**
  * @brief  清空任务队列
  * @param  无
  * @retval 无
  */
void Task_Clear(void)
{
    s_taskQueue.head = 0;
    s_taskQueue.tail = 0;
    s_taskQueue.count = 0;
    s_taskQueue.isRunning = false;
    Motor_Stop();
    USART1_SendString("[Task] Queue cleared\r\n");
}

/**
  * @brief  停止当前任务
  * @param  无
  * @retval 无
  */
void Task_Stop(void)
{
    Motor_Stop();
    s_taskQueue.isRunning = false;
    s_currentTask.isActive = false;
    USART1_SendString("[Task] Stopped\r\n");
}

/**
  * @brief  检查任务是否在运行
  * @param  无
  * @retval true:运行中 false:停止
  */
bool Task_IsRunning(void)
{
    return s_taskQueue.isRunning;
}

/**
  * @brief  获取剩余任务数
  * @param  无
  * @retval 任务数量
  */
uint8_t Task_GetRemaining(void)
{
    return s_taskQueue.count;
}

/**
  * @brief  执行前进任务
  * @param  distance_mm: 距离 mm
  * @param  speed: 速度
  * @retval 无
  */
void Task_Forward(float distance_mm, uint8_t speed)
{
    Task_Add(TASK_FORWARD, distance_mm, speed);
}

/**
  * @brief  执行后退任务
  * @param  distance_mm: 距离 mm
  * @param  speed: 速度
  * @retval 无
  */
void Task_Backward(float distance_mm, uint8_t speed)
{
    Task_Add(TASK_BACKWARD, distance_mm, speed);
}

/**
  * @brief  执行左转任务
  * @param  angle_deg: 角度 °
  * @param  speed: 速度
  * @retval 无
  */
void Task_TurnLeft(float angle_deg, uint8_t speed)
{
    Task_Add(TASK_TURN_LEFT, angle_deg, speed);
}

/**
  * @brief  执行右转任务
  * @param  angle_deg: 角度 °
  * @param  speed: 速度
  * @retval 无
  */
void Task_TurnRight(float angle_deg, uint8_t speed)
{
    Task_Add(TASK_TURN_RIGHT, angle_deg, speed);
}

/**
  * @brief  运行任务队列 (核心控制逻辑)
  * @param  无
  * @retval 无
  */
void Task_Run(void)
{
    MotionTask_t *task;
    float currentDistance;
    float errorDistance, errorAngle;
    int8_t speedL, speedR;
    
    /* 如果没有任务或已停止，返回 */
    if (s_taskQueue.count == 0) {
        if (s_taskQueue.isRunning) {
            Motor_Stop();
            s_taskQueue.isRunning = false;
            USART1_SendString("[Task] All tasks done\r\n");
        }
        return;
    }
    
    s_taskQueue.isRunning = true;
    task = &s_taskQueue.tasks[s_taskQueue.head];
    
    /* 新任务初始化 */
    if (!s_currentTask.isActive) {
        s_currentTask.startDistance = s_odometer.totalDistance;
        s_currentTask.startYaw = s_odometer.currentYaw;
        s_currentTask.startLeft = Encoder_GetLeft();
        s_currentTask.startRight = Encoder_GetRight();
        s_currentTask.delayStartTick = 0;  /* 清零延时 */
        s_currentTask.isActive = true;
        
        switch (task->type) {
            case TASK_FORWARD:
                s_currentTask.targetDistance = task->value;
                USART1_Printf("[Task] Fwd %.0f mm\r\n", task->value);
                break;
            case TASK_BACKWARD:
                s_currentTask.targetDistance = task->value;
                USART1_Printf("[Task] Back %.0f mm\r\n", task->value);
                break;
            case TASK_TURN_LEFT:
                s_currentTask.targetAngle = task->value;
                USART1_Printf("[Task] Left %.0f deg\r\n", task->value);
                break;
            case TASK_TURN_RIGHT:
                s_currentTask.targetAngle = task->value;
                USART1_Printf("[Task] Right %.0f deg\r\n", task->value);
                break;
            case TASK_STOP:
                s_currentTask.targetDistance = 0;
                USART1_Printf("[Task] Stop %d ms\r\n", (int)task->value);
                break;
            default:
                break;
        }
    }
    
    /* 执行任务 */
    switch (task->type) {
        case TASK_FORWARD:
            currentDistance = s_odometer.totalDistance - s_currentTask.startDistance;
            errorDistance = s_currentTask.targetDistance - currentDistance;
            
            if (fabs(errorDistance) < 5.0f) {  /* 到达目标 */
                Motor_Stop();
                USART1_Printf("[Fwd] Done! %.0f mm\r\n", currentDistance);
                goto task_complete;
            }
            
            /* PID闭环控制 - 使用MPU6050保持航向 */
            {
                int8_t pidCorrection;
                pidCorrection = PID_StraightControl(s_odometer.currentYaw, 
                                                    s_currentTask.startYaw, 
                                                    task->speed);
                speedL = task->speed + pidCorrection;
                speedR = task->speed - pidCorrection;
                
                if (speedL > 99) speedL = 99;
                if (speedL < 0) speedL = 0;
                if (speedR > 99) speedR = 99;
                if (speedR < 0) speedR = 0;
                
                Motor_SetRaw(speedL, speedR);
                
                /* 调试输出：每500ms显示一次航向修正 */
                static uint32_t lastFwdDebug = 0;
                if (HAL_GetTick() - lastFwdDebug > 500) {
                    lastFwdDebug = HAL_GetTick();
                    USART1_Printf("[Fwd] dist:%.0f err:%.0f yaw:%.1f corr:%d\r\n",
                                 currentDistance, errorDistance, 
                                 s_odometer.currentYaw, pidCorrection);
                }
            }
            break;
            
        case TASK_BACKWARD:
            currentDistance = s_odometer.totalDistance - s_currentTask.startDistance;
            errorDistance = s_currentTask.targetDistance - currentDistance;
            
            if (fabs(errorDistance) < 5.0f) {  /* 到达目标 */
                Motor_Stop();
                USART1_Printf("[Back] Done! %.0f mm\r\n", currentDistance);
                goto task_complete;
            }
            
            /* PID闭环控制 - 使用MPU6050保持航向 */
            {
                int8_t pidCorrection;
                pidCorrection = PID_StraightControl(s_odometer.currentYaw, 
                                                    s_currentTask.startYaw, 
                                                    task->speed);
                speedL = -(task->speed + pidCorrection);
                speedR = -(task->speed - pidCorrection);
                
                if (speedL > 0) speedL = 0;
                if (speedL < -99) speedL = -99;
                if (speedR > 0) speedR = 0;
                if (speedR < -99) speedR = -99;
                
                Motor_SetRaw(speedL, speedR);
                
                /* 调试输出 */
                static uint32_t lastBackDebug = 0;
                if (HAL_GetTick() - lastBackDebug > 500) {
                    lastBackDebug = HAL_GetTick();
                    USART1_Printf("[Back] dist:%.0f err:%.0f yaw:%.1f corr:%d\r\n",
                                 currentDistance, errorDistance, 
                                 s_odometer.currentYaw, pidCorrection);
                }
            }
            break;
            
        case TASK_TURN_LEFT:
            /* 使用编码器差值计算转向角度 - 与wheel_ctrl.c相同逻辑 */
            {
                int32_t leftCnt = Encoder_GetLeft();
                int32_t rightCnt = Encoder_GetRight();
                /* 相对变化量（带符号）：后退为负，前进为正 */
                int32_t relLeft = leftCnt - s_currentTask.startLeft;
                int32_t relRight = rightCnt - s_currentTask.startRight;
                /* 左转时：左轮后退(relLeft<0)，右轮前进(relRight>0) */
                /* 总转动量 = 两轮运动量之和的绝对值（都表示远离零点） */
                int32_t totalDelta = abs(relLeft) + abs(relRight);
                float avgDelta = totalDelta / 2.0f;
                /* 计算角度 */
                float arcLength = avgDelta * MM_PER_PULSE;
                float turnedAngle = (arcLength / (WHEEL_RADIUS_MM / 2.0f)) * (180.0f / 3.14159f);
                errorAngle = s_currentTask.targetAngle - turnedAngle;
                
                /* 调试输出 */
                static uint32_t lastDebug = 0;
                if (HAL_GetTick() - lastDebug > 100) {
                    lastDebug = HAL_GetTick();
                    USART1_Printf("[L] relL:%d relR:%d turn:%.1f err:%.1f spd:%d\r\n", 
                                 relLeft, relRight, turnedAngle, errorAngle, task->speed);
                }
                
                if (fabs(errorAngle) < 5.0f) {
                    Motor_Stop();
                    USART1_Printf("[Left] DONE! turn:%.1f target:%.1f\r\n", 
                                 turnedAngle, s_currentTask.targetAngle);
                    goto task_complete;
                }
                
                /* 减速 */
                uint8_t turnSpeed = task->speed;
                if (fabs(errorAngle) < 30.0f) turnSpeed = task->speed / 2;
                if (fabs(errorAngle) < 15.0f) turnSpeed = task->speed / 3;
                if (fabs(errorAngle) < 8.0f) turnSpeed = 5;
                
                USART1_Printf("[L] TurnLeft spd=%d\r\n", turnSpeed);
                Motor_TurnLeft(turnSpeed, TURN_MODE_INPLACE);
            }
            break;
            
        case TASK_TURN_RIGHT:
            /* 使用编码器差值计算转向角度 - 与wheel_ctrl.c相同逻辑 */
            {
                int32_t leftCnt = Encoder_GetLeft();
                int32_t rightCnt = Encoder_GetRight();
                /* 相对变化量 */
                int32_t relLeft = leftCnt - s_currentTask.startLeft;
                int32_t relRight = rightCnt - s_currentTask.startRight;
                /* 右转时：左轮前进(relLeft>0)，右轮后退(relRight<0) */
                int32_t totalDelta = abs(relLeft) + abs(relRight);
                float avgDelta = totalDelta / 2.0f;
                float arcLength = avgDelta * MM_PER_PULSE;
                float turnedAngle = (arcLength / (WHEEL_RADIUS_MM / 2.0f)) * (180.0f / 3.14159f);
                errorAngle = s_currentTask.targetAngle - turnedAngle;
                
                /* 调试输出 */
                static uint32_t lastDebug = 0;
                if (HAL_GetTick() - lastDebug > 100) {
                    lastDebug = HAL_GetTick();
                    USART1_Printf("[R] relL:%d relR:%d turn:%.1f err:%.1f spd:%d\r\n", 
                                 relLeft, relRight, turnedAngle, errorAngle, task->speed);
                }
                
                if (fabs(errorAngle) < 5.0f) {
                    Motor_Stop();
                    USART1_Printf("[Right] DONE! turn:%.1f target:%.1f\r\n", 
                                 turnedAngle, s_currentTask.targetAngle);
                    goto task_complete;
                }
                
                /* 减速 */
                uint8_t turnSpeed = task->speed;
                if (fabs(errorAngle) < 30.0f) turnSpeed = task->speed / 2;
                if (fabs(errorAngle) < 15.0f) turnSpeed = task->speed / 3;
                if (fabs(errorAngle) < 8.0f) turnSpeed = 5;
                
                USART1_Printf("[R] TurnRight spd=%d\r\n", turnSpeed);
                Motor_TurnRight(turnSpeed, TURN_MODE_INPLACE);
            }
            break;
            
        case TASK_STOP:
            Motor_Stop();
            osDelay((uint32_t)task->value);
            goto task_complete;
            
        case TASK_ARM_POSE:
            /* 机械臂姿态任务 - 非阻塞设置 */
            switch ((int)task->value) {
                case ARM_TASK_HOME:  Arm_SetPresetPose(ARM_POSE_HOME); break;
                case ARM_TASK_READY: Arm_SetPresetPose(ARM_POSE_READY); break;
                case ARM_TASK_PICK:  Arm_SetPresetPose(ARM_POSE_PICK); break;
                case ARM_TASK_PLACE: Arm_SetPresetPose(ARM_POSE_PLACE); break;
                case ARM_TASK_FOLD:  Arm_SetPresetPose(ARM_POSE_FOLD); break;
                default: break;
            }
            USART1_Printf("[Arm] Pose %d\r\n", (int)task->value);
            goto task_complete;
            
        case TASK_ARM_GRIP:
            /* 机械臂夹爪任务 */
            if ((int)task->value == ARM_TASK_CLOSE) {
                Arm_GripClose();
                USART1_Printf("[Arm] Grip close\r\n");
            } else {
                Arm_GripOpen();
                USART1_Printf("[Arm] Grip open\r\n");
            }
            goto task_complete;
            
        case TASK_ARM_DELAY:
            /* 机械臂延时 - 使用非阻塞方式 */
            if (s_currentTask.delayStartTick == 0) {
                s_currentTask.delayStartTick = HAL_GetTick();
                USART1_Printf("[Arm] Delay %dms...\r\n", (int)task->value);
                return;  /* 首次进入，开始延时 */
            }
            if (HAL_GetTick() - s_currentTask.delayStartTick < (uint32_t)task->value) {
                return;  /* 继续等待 */
            }
            /* 延时完成 */
            s_currentTask.delayStartTick = 0;
            USART1_Printf("[Arm] Delay done\r\n");
            goto task_complete;
            
        default:
            goto task_complete;
    }
    
    return;
    
task_complete:
    /* 任务完成，切换到下一个 */
    s_currentTask.isActive = false;
    s_taskQueue.head = (s_taskQueue.head + 1) % MAX_TASKS;
    s_taskQueue.count--;
    osDelay(200);  /* 任务间隔 */
}

/**
  * @brief  运动规划器更新 (需在主循环中定期调用，建议10-20ms)
  * @param  无
  * @retval 无
  */
void MotionPlanner_Update(void)
{
    /* 更新里程 */
    Odometer_Update();
    
    /* 运行任务 */
    Task_Run();
    
    /* 实时里程显示 */
    if (g_odometerAutoDisplay) {
        uint32_t now = HAL_GetTick();
        if (now - s_lastOdoDisplayTime >= ODO_DISPLAY_INTERVAL) {
            s_lastOdoDisplayTime = now;
            /* 简单单行显示，不刷屏 */
            USART1_Printf("[ODO] T:%.1fcm X:%.1f Y:%.1f Yaw:%.0f\r\n",
                s_odometer.totalDistance / 10.0f,
                s_odometer.currentX / 10.0f,
                s_odometer.currentY / 10.0f,
                s_odometer.currentYaw);
        }
    }
}
