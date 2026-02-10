/**
  ******************************************************************************
  * @file    wheel_ctrl_v3.c
  * @brief   轮子控制 V3 - 彻底修复版
  *          1. 电机先停稳再复位编码器
  *          2. 更精确的到位检测
  *          3. 超调自动回退
  ******************************************************************************
  */

#include "wheel_ctrl.h"
#include "motion_planner.h"
#include "motor_ctrl.h"
#include "usart1_comm.h"
#include "cmsis_os.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

/* V3 状态机 - 使用头文件的 WheelState_t */
typedef struct {
    WheelState_t state;
    int32_t startLeft;      /* 起始左编码器 */
    int32_t startRight;     /* 起始右编码器 */
    int32_t targetDeltaL;   /* 左轮目标变化量 */
    int32_t targetDeltaR;   /* 右轮目标变化量 */
    int8_t maxSpeed;        /* 最大速度 */
    int8_t curSpeedL;       /* 当前左速度 */
    int8_t curSpeedR;       /* 当前右速度 */
    uint32_t updateCount;   /* 更新计数 */
    uint32_t arriveCount;   /* 到位计数 */
} WheelCtrlV3_t;

static WheelCtrlV3_t s_wc = {0};

/* 参数配置 */
#define POS_THRESHOLD       5       /* 到位阈值：5个计数 */
#define SLOWDOWN_START      150     /* 开始减速距离 */
#define MIN_SPEED           6       /* 最小速度（用于最后接近） */
#define OVERSHOOT_SPEED     4       /* 超调回退速度 */
#define ARRIVE_DELAY        5       /* 到位后延时停止 */

void WheelCtrl_Init(void)
{
    memset(&s_wc, 0, sizeof(s_wc));
    s_wc.state = WHEEL_STATE_STOP;
    USART1_SendString("[WheelV3] Init OK\r\n");
}

/* 获取相对编码器变化 */
static inline int32_t GetRelLeft(void)  { return Encoder_GetLeft() - s_wc.startLeft; }
static inline int32_t GetRelRight(void) { return Encoder_GetRight() - s_wc.startRight; }

/**
  * @brief  电机先停稳，再复位编码器 - 关键！
  */
void WheelCtrl_Reset(void)
{
    int i;
    int32_t lastL, lastR, currL, currR;
    
    /* 1. 先停止电机 */
    Motor_Stop();
    
    /* 2. 等待电机完全停稳 - 关键！ */
    USART1_SendString("[Reset] Stopping motor...\r\n");
    for (i = 0; i < 20; i++) {  /* 等待200ms */
        lastL = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        lastR = (int32_t)__HAL_TIM_GET_COUNTER(&htim3);
        osDelay(10);
        currL = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
        currR = (int32_t)__HAL_TIM_GET_COUNTER(&htim3);
        
        /* 如果连续两次读数相同，说明已停稳 */
        if (lastL == currL && lastR == currR) {
            break;
        }
    }
    
    /* 3. 现在安全复位编码器 */
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    
    /* 4. 清零软件状态 */
    s_wc.startLeft = 0;
    s_wc.startRight = 0;
    memset(&s_wc, 0, sizeof(s_wc));
    s_wc.state = WHEEL_STATE_STOP;
    
    osDelay(20);
    
    /* 5. 验证复位结果 */
    currL = Encoder_GetLeft();
    currR = Encoder_GetRight();
    USART1_Printf("[Reset] L=%d R=%d (stopped %dms)\r\n", currL, currR, i * 10);
}

void WheelCtrl_Stop(void)
{
    Motor_Stop();
    s_wc.state = WHEEL_STATE_STOP;
}

/**
  * @brief  智能速度计算 - 带减速和超调回退
  */
static int8_t CalcSpeedSmart(int32_t currentDelta, int32_t targetDelta, int8_t maxSpeed)
{
    int32_t remain = targetDelta - currentDelta;  /* 剩余距离 */
    int32_t absRemain = abs(remain);
    int8_t speed;
    
    /* 到位检查 */
    if (absRemain <= POS_THRESHOLD) {
        return 0;
    }
    
    /* 检查是否超调 */
    bool overshoot = (targetDelta > 0 && currentDelta > targetDelta) ||
                     (targetDelta < 0 && currentDelta < targetDelta);
    
    if (overshoot) {
        /* 超调了！低速回退 */
        speed = OVERSHOOT_SPEED;
        if (remain > 0) return speed;   /* 需要正转回退 */
        else return -speed;              /* 需要反转回退 */
    }
    
    /* 正常速度规划 */
    if (absRemain > SLOWDOWN_START) {
        /* 远离目标：全速 */
        speed = abs(maxSpeed);
    } else {
        /* 接近目标：平滑减速，但不低于MIN_SPEED */
        int32_t ratio = absRemain * 100 / SLOWDOWN_START;  /* 0-100 */
        speed = (int8_t)(abs(maxSpeed) * ratio / 100);
        if (speed < MIN_SPEED) speed = MIN_SPEED;
    }
    
    /* 方向 */
    return (remain > 0) ? speed : -speed;
}

/**
  * @brief  启动转向（原地转）
  */
void WheelCtrl_TurnRev(float revs, int8_t maxSpeed)
{
    int32_t counts;
    
    /* 限制速度，保证精度 */
    if (maxSpeed > 25) maxSpeed = 25;
    if (maxSpeed < 5) maxSpeed = 5;
    
    /* 先停稳复位 */
    WheelCtrl_Reset();
    
    /* 记录起始 */
    s_wc.startLeft = Encoder_GetLeft();
    s_wc.startRight = Encoder_GetRight();
    
    /* 计算目标 */
    counts = (int32_t)(revs * ENCODER_COUNTS_PER_REV);
    
    if (counts > 0) {
        /* 左转：左退右进 */
        s_wc.targetDeltaL = -counts;
        s_wc.targetDeltaR = counts;
    } else {
        /* 右转：左进右退 */
        s_wc.targetDeltaL = -counts;  /* counts为负，负负得正 */
        s_wc.targetDeltaR = counts;   /* counts为负 */
    }
    
    s_wc.maxSpeed = maxSpeed;
    s_wc.curSpeedL = (s_wc.targetDeltaL > 0) ? maxSpeed : -maxSpeed;
    s_wc.curSpeedR = (s_wc.targetDeltaR > 0) ? maxSpeed : -maxSpeed;
    s_wc.state = WHEEL_STATE_RUNNING;
    s_wc.arriveCount = 0;
    
    USART1_Printf("\r\n[Turn] %.2f rev, spd=%d%%\r\n", revs, maxSpeed);
    USART1_Printf("Target: dL=%d dR=%d\r\n", s_wc.targetDeltaL, s_wc.targetDeltaR);
    
    Motor_SetLeft(s_wc.curSpeedL);
    Motor_SetRight(s_wc.curSpeedR);
}

/**
  * @brief  启动直线（两轮同向）
  */
void WheelCtrl_BothRev(float revs, int8_t maxSpeed)
{
    int32_t counts;
    
    if (maxSpeed > 30) maxSpeed = 30;
    if (maxSpeed < 5) maxSpeed = 5;
    
    WheelCtrl_Reset();
    
    s_wc.startLeft = Encoder_GetLeft();
    s_wc.startRight = Encoder_GetRight();
    
    counts = (int32_t)(revs * ENCODER_COUNTS_PER_REV);
    s_wc.targetDeltaL = counts;
    s_wc.targetDeltaR = counts;
    s_wc.maxSpeed = (counts >= 0) ? maxSpeed : -maxSpeed;
    s_wc.curSpeedL = s_wc.maxSpeed;
    s_wc.curSpeedR = s_wc.maxSpeed;
    s_wc.state = WHEEL_STATE_RUNNING;
    s_wc.arriveCount = 0;
    
    USART1_Printf("\r\n[Straight] %.2f rev\r\n", revs);
    Motor_SetRaw(s_wc.curSpeedL, s_wc.curSpeedR);
}

/**
  * @brief  轮询更新 - 在任务中调用
  */
void WheelCtrl_Update(void)
{
    int32_t dL, dR;
    int8_t newSpeedL, newSpeedR;
    
    if (s_wc.state != WHEEL_STATE_RUNNING) return;
    
    /* 获取当前变化量 */
    dL = GetRelLeft();
    dR = GetRelRight();
    
    s_wc.updateCount++;
    
    /* 调试输出（每5次） */
    if (s_wc.updateCount % 5 == 0) {
        USART1_Printf("[#%d] dL:%d/%d dR:%d/%d\r\n",
                     s_wc.updateCount, dL, s_wc.targetDeltaL, dR, s_wc.targetDeltaR);
    }
    
    /* 计算新速度 */
    newSpeedL = CalcSpeedSmart(dL, s_wc.targetDeltaL, s_wc.maxSpeed);
    newSpeedR = CalcSpeedSmart(dR, s_wc.targetDeltaR, s_wc.maxSpeed);
    
    /* 应用速度变化 */
    if (newSpeedL != s_wc.curSpeedL) {
        s_wc.curSpeedL = newSpeedL;
        Motor_SetLeft(newSpeedL);
        if (s_wc.updateCount % 5 == 0) {
            USART1_Printf("[L] Spd=%d\r\n", newSpeedL);
        }
    }
    if (newSpeedR != s_wc.curSpeedR) {
        s_wc.curSpeedR = newSpeedR;
        Motor_SetRight(newSpeedR);
        if (s_wc.updateCount % 5 == 0) {
            USART1_Printf("[R] Spd=%d\r\n", newSpeedR);
        }
    }
    
    /* 到位检测 */
    if (newSpeedL == 0 && newSpeedR == 0) {
        s_wc.arriveCount++;
        if (s_wc.arriveCount >= ARRIVE_DELAY) {
            Motor_Stop();
            s_wc.state = WHEEL_STATE_ARRIVED;
            USART1_Printf("[Done] Final: dL=%d dR=%d, err=%d/%d\r\n",
                         dL, dR, dL - s_wc.targetDeltaL, dR - s_wc.targetDeltaR);
        }
    } else {
        s_wc.arriveCount = 0;
    }
}

/* 兼容接口 */
bool WheelCtrl_IsArrived(void) { return (s_wc.state == WHEEL_STATE_ARRIVED); }
bool WheelCtrl_IsRunning(void) { return (s_wc.state == WHEEL_STATE_RUNNING); }
void WheelCtrl_SetDebug(bool enable) { (void)enable; }
void WheelCtrl_WaitFinish(void) { while(WheelCtrl_IsRunning()) osDelay(10); }
void WheelCtrl_PrintStatus(void) { 
    USART1_Printf("[Status] State=%d L=%d R=%d\r\n", 
                 s_wc.state, Encoder_GetLeft(), Encoder_GetRight()); 
}
void WheelCtrl_LeftRev(float revs, int8_t speed) { (void)revs; (void)speed; }
void WheelCtrl_RightRev(float revs, int8_t speed) { (void)revs; (void)speed; }
void WheelCtrl_ForwardMM(int32_t mm, int8_t speed) { 
    WheelCtrl_BothRev((float)mm / WHEEL_PERIMETER_MM, speed); 
}
void WheelCtrl_BackwardMM(int32_t mm, int8_t speed) { 
    WheelCtrl_BothRev(-(float)mm / WHEEL_PERIMETER_MM, speed); 
}
