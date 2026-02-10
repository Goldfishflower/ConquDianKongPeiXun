/**
  ******************************************************************************
  * @file    arm_control.c
  * @brief   机械臂协调控制实现
  *          实现4自由度机械臂的协调运动控制
  *          A0-底座旋转, A1-大臂前后, A2-小臂上下(联动), A3-夹子
  ******************************************************************************
  */

#include "arm_control.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include <math.h>

/* 当前姿态缓存 */
static ArmPose_t s_currentPose = {90, 90, 90, 0};
static bool s_gripClosed = false;

/**
  * @brief  应用当前姿态到舵机
  * @param  无
  * @retval 无
  */
static void Arm_ApplyPose(void)
{
    Servo_SetAngle(SERVO_BASE, s_currentPose.base);
    Servo_SetAngle(SERVO_ARM_BIG, s_currentPose.big);
    Servo_SetAngle(SERVO_ARM_SMALL, s_currentPose.small);
    Servo_SetAngle(SERVO_GRIPPER, s_currentPose.grip);
}

/**
  * @brief  初始化机械臂
  * @param  无
  * @retval 无
  */
void Arm_Init(void)
{
    /* 设置初始姿态 */
    s_currentPose.base = ARM_BASE_CENTER;
    s_currentPose.big = 90;
    s_currentPose.small = 90;
    s_currentPose.grip = ARM_GRIP_OPEN;
    s_gripClosed = false;
    
    Arm_ApplyPose();
    USART1_SendString("[ARM] Init OK\r\n");
}

/**
  * @brief  复位机械臂到初始姿态
  * @param  无
  * @retval 无
  */
void Arm_Reset(void)
{
    s_currentPose.base = ARM_BASE_CENTER;
    s_currentPose.big = 90;
    s_currentPose.small = 90;
    s_currentPose.grip = ARM_GRIP_OPEN;
    s_gripClosed = false;
    
    Arm_ApplyPose();
    USART1_SendString("[ARM] Reset\r\n");
}

/**
  * @brief  设置底座旋转角度
  * @param  angle: 0-180 (0=最左, 90=中间, 180=最右)
  * @retval 无
  */
void Arm_SetBase(uint8_t angle)
{
    if (angle > ARM_BASE_MAX) angle = ARM_BASE_MAX;
    s_currentPose.base = angle;
    Servo_SetAngle(SERVO_BASE, angle);
}

/**
  * @brief  设置大臂角度 (前后运动)
  * @param  angle: 角度值
  * @retval 无
  * @note   小角度=往前/下, 大角度=往后/上
  */
void Arm_SetBig(uint8_t angle)
{
    if (angle < ARM_BIG_MIN) angle = ARM_BIG_MIN;
    if (angle > ARM_BIG_MAX) angle = ARM_BIG_MAX;
    s_currentPose.big = angle;
    Servo_SetAngle(SERVO_ARM_BIG, angle);
}

/**
  * @brief  设置小臂角度 (上下运动)
  * @param  angle: 角度值
  * @retval 无
  * @note   小角度=往下, 大角度=往上
  */
void Arm_SetSmall(uint8_t angle)
{
    if (angle < ARM_SMALL_MIN) angle = ARM_SMALL_MIN;
    if (angle > ARM_SMALL_MAX) angle = ARM_SMALL_MAX;
    s_currentPose.small = angle;
    Servo_SetAngle(SERVO_ARM_SMALL, angle);
}

/**
  * @brief  设置夹子角度
  * @param  angle: 0-180 (0=打开, 120=夹紧)
  * @retval 无
  */
void Arm_SetGrip(uint8_t angle)
{
    if (angle > 180) angle = 180;
    s_currentPose.grip = angle;
    s_gripClosed = (angle > ARM_GRIP_OPEN + 20);
    Servo_SetAngle(SERVO_GRIPPER, angle);
}

/**
  * @brief  机械臂往前伸 (A1和A2联动)
  * @param  distance: 伸出的距离百分比 0-100
  * @retval 无
  * @note   往前伸时，小臂自动调整保持末端高度
  */
void Arm_MoveForward(uint8_t distance)
{
    if (distance > 100) distance = 100;
    
    /* 计算目标角度 */
    uint8_t targetBig = ARM_BIG_MAX - (distance * (ARM_BIG_MAX - ARM_BIG_MIN) / 100);
    
    /* 联动计算：往前伸时，小臂需要往上抬以保持高度 */
    /* 简化公式：小臂 = 90 + (大臂偏移量) * 0.8 */
    int8_t bigOffset = 90 - targetBig;  /* 往前为负 */
    int16_t targetSmall = 90 + bigOffset * 8 / 10;
    
    if (targetSmall < ARM_SMALL_MIN) targetSmall = ARM_SMALL_MIN;
    if (targetSmall > ARM_SMALL_MAX) targetSmall = ARM_SMALL_MAX;
    
    s_currentPose.big = targetBig;
    s_currentPose.small = (uint8_t)targetSmall;
    
    Servo_SetAngle(SERVO_ARM_BIG, s_currentPose.big);
    Servo_SetAngle(SERVO_ARM_SMALL, s_currentPose.small);
    
    USART1_Printf("[ARM] Fwd %d%%: Big=%d, Small=%d\r\n", 
                  distance, s_currentPose.big, s_currentPose.small);
}

/**
  * @brief  机械臂往后缩 (A1和A2联动)
  * @param  distance: 缩回的距离百分比 0-100
  * @retval 无
  */
void Arm_MoveBackward(uint8_t distance)
{
    Arm_MoveForward(100 - distance);
}

/**
  * @brief  调整机械臂末端高度
  * @param  height: -100到+100 (负=降低, 正=抬高)
  * @retval 无
  */
void Arm_MoveHeight(int8_t height)
{
    if (height > 100) height = 100;
    if (height < -100) height = -100;
    
    /* 高度调整主要通过小臂实现 */
    int16_t targetSmall = 90 + height * 6 / 10;
    if (targetSmall < ARM_SMALL_MIN) targetSmall = ARM_SMALL_MIN;
    if (targetSmall > ARM_SMALL_MAX) targetSmall = ARM_SMALL_MAX;
    
    s_currentPose.small = (uint8_t)targetSmall;
    Servo_SetAngle(SERVO_ARM_SMALL, s_currentPose.small);
    
    USART1_Printf("[ARM] Height %d: Small=%d\r\n", height, s_currentPose.small);
}

/**
  * @brief  设置完整姿态
  * @param  base: 底座角度
  * @param  big: 大臂角度
  * @param  small: 小臂角度
  * @param  grip: 夹子角度
  * @retval 无
  */
void Arm_SetPose(uint8_t base, uint8_t big, uint8_t small, uint8_t grip)
{
    s_currentPose.base = base;
    s_currentPose.big = big;
    s_currentPose.small = small;
    s_currentPose.grip = grip;
    s_gripClosed = (grip > ARM_GRIP_OPEN + 20);
    
    Arm_ApplyPose();
    
    USART1_Printf("[ARM] Pose: Base=%d, Big=%d, Small=%d, Grip=%d\r\n",
                  base, big, small, grip);
}

/**
  * @brief  设置预定义姿态
  * @param  pose: 预设姿态枚举
  * @retval 无
  */
void Arm_SetPresetPose(ArmPresetPose_t pose)
{
    switch (pose) {
        case ARM_POSE_HOME:
            Arm_SetPose(90, 90, 90, ARM_GRIP_OPEN);
            USART1_SendString("[ARM] Home pose\r\n");
            break;
            
        case ARM_POSE_READY:
            Arm_SetPose(90, 120, 60, ARM_GRIP_OPEN);
            USART1_SendString("[ARM] Ready pose\r\n");
            break;
            
        case ARM_POSE_PICK:
            Arm_SetPose(90, 60, 120, ARM_GRIP_OPEN);
            USART1_SendString("[ARM] Pick pose\r\n");
            break;
            
        case ARM_POSE_PLACE:
            Arm_SetPose(90, 60, 120, ARM_GRIP_CLOSE);
            USART1_SendString("[ARM] Place pose\r\n");
            break;
            
        case ARM_POSE_FOLD:
            Arm_SetPose(90, 150, 30, ARM_GRIP_OPEN);
            USART1_SendString("[ARM] Folded\r\n");
            break;
            
        default:
            break;
    }
}

/**
  * @brief  打开夹子
  * @param  无
  * @retval 无
  */
void Arm_GripOpen(void)
{
    s_currentPose.grip = ARM_GRIP_OPEN;
    s_gripClosed = false;
    Servo_SetAngle(SERVO_GRIPPER, ARM_GRIP_OPEN);
    USART1_SendString("[ARM] Gripper open\r\n");
}

/**
  * @brief  关闭夹子
  * @param  无
  * @retval 无
  */
void Arm_GripClose(void)
{
    s_currentPose.grip = ARM_GRIP_CLOSE;
    s_gripClosed = true;
    Servo_SetAngle(SERVO_GRIPPER, ARM_GRIP_CLOSE);
    USART1_SendString("[ARM] Gripper close\r\n");
}

/**
  * @brief  切换夹子状态
  * @param  无
  * @retval 无
  */
void Arm_GripToggle(void)
{
    if (s_gripClosed) {
        Arm_GripOpen();
    } else {
        Arm_GripClose();
    }
}

/**
  * @brief  夹取动作序列
  * @param  无
  * @retval 无
  */
void Arm_PickSequence(void)
{
    USART1_SendString("\r\n[ARM] Pick sequence...\r\n");
    
    /* 1. Open gripper */
    Arm_GripOpen();
    osDelay(500);
    
    /* 2. Move to pick pos */
    Arm_SetPresetPose(ARM_POSE_PICK);
    osDelay(800);
    
    /* 3. Close gripper */
    Arm_GripClose();
    osDelay(500);
    
    /* 4. Lift up */
    Arm_MoveHeight(30);
    osDelay(500);
    
    USART1_SendString("[ARM] Pick done!\r\n\r\n");
}

/**
  * @brief  放置动作序列
  * @param  无
  * @retval 无
  */
void Arm_PlaceSequence(void)
{
    USART1_SendString("\r\n[ARM] Place sequence...\r\n");
    
    /* 1. Move to place pos */
    Arm_MoveHeight(-20);
    osDelay(500);
    
    /* 2. Open to release */
    Arm_GripOpen();
    osDelay(500);
    
    /* 3. Lift and reset */
    Arm_MoveHeight(30);
    osDelay(500);
    Arm_SetPresetPose(ARM_POSE_READY);
    
    USART1_SendString("[ARM] Place done!\r\n\r\n");
}

/**
  * @brief  获取当前姿态
  * @param  pose: 姿态结构体指针
  * @retval 无
  */
void Arm_GetPose(ArmPose_t *pose)
{
    if (pose != NULL) {
        pose->base = s_currentPose.base;
        pose->big = s_currentPose.big;
        pose->small = s_currentPose.small;
        pose->grip = s_currentPose.grip;
    }
}

/**
  * @brief  检查夹子是否关闭
  * @param  无
  * @retval true:关闭 false:打开
  */
bool Arm_IsGripClosed(void)
{
    return s_gripClosed;
}
