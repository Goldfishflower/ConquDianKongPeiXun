/**
  ******************************************************************************
  * @file    servo.c
  * @brief   SG90舵机控制实现 (180度版本)
  *          使用TIM5: CH1(PA0), CH2(PA1), CH3(PA2), CH4(PA3)
  *          PWM频率: 50Hz (周期20ms)
  *          脉宽范围: 0.5ms(0度) ~ 2.5ms(180度)
  *          对应CCR: 500 ~ 2500
  ******************************************************************************
  */

#include "servo.h"
#include "cmsis_os.h"

/* 当前角度值缓存 */
static uint8_t s_servoAngles[SERVO_NUM] = {0};

/* 通道映射表 */
static uint32_t s_servoChannels[SERVO_NUM] = {
    SERVO_CH1,  /* BASE */
    SERVO_CH2,  /* ARM_BIG */
    SERVO_CH3,  /* ARM_SMALL */
    SERVO_CH4   /* GRIPPER */
};

/**
  * @brief  角度转换为PWM脉宽值
  * @param  angle: 角度 0-180
  * @retval PWM脉宽值 500-2500
  */
static uint16_t Servo_AngleToPulse(uint8_t angle)
{
    uint16_t pulse;
    
    /* 限幅 */
    if (angle > SERVO_ANGLE_MAX) {
        angle = SERVO_ANGLE_MAX;
    }
    
    /* 线性映射: pulse = 500 + angle * (2000/180) */
    pulse = SERVO_PULSE_MIN + (uint16_t)angle * 2000 / 180;
    
    return pulse;
}

/**
  * @brief  初始化舵机 (设置所有舵机到初始位置)
  * @param  无
  * @retval 无
  */
void Servo_Init(void)
{
    uint8_t i;
    
    /* 初始化所有舵机到90度(中间位置) */
    for (i = 0; i < SERVO_NUM; i++) {
        s_servoAngles[i] = 90;
        Servo_SetAngle((ServoID_t)i, 90);
    }
    
    osDelay(500);  /* 等待舵机到位 */
}

/**
  * @brief  设置单个舵机角度
  * @param  id:    舵机编号 SERVO_BASE ~ SERVO_GRIPPER
  * @param  angle: 目标角度 0-180
  * @retval 无
  */
void Servo_SetAngle(ServoID_t id, uint8_t angle)
{
    uint16_t pulse;
    
    if (id >= SERVO_NUM) {
        return;
    }
    
    /* 限幅 */
    if (angle > SERVO_ANGLE_MAX) {
        angle = SERVO_ANGLE_MAX;
    }
    
    /* 保存角度 */
    s_servoAngles[id] = angle;
    
    /* 转换为脉宽值并设置 */
    pulse = Servo_AngleToPulse(angle);
    __HAL_TIM_SET_COMPARE(&SERVO_TIM, s_servoChannels[id], pulse);
}

/**
  * @brief  同时设置4个舵机角度
  * @param  angle1: 舵机1角度 (BASE)
  * @param  angle2: 舵机2角度 (ARM_BIG)
  * @param  angle3: 舵机3角度 (ARM_SMALL)
  * @param  angle4: 舵机4角度 (GRIPPER)
  * @retval 无
  */
void Servo_SetAngleAll(uint8_t angle1, uint8_t angle2, uint8_t angle3, uint8_t angle4)
{
    Servo_SetAngle(SERVO_BASE, angle1);
    Servo_SetAngle(SERVO_ARM_BIG, angle2);
    Servo_SetAngle(SERVO_ARM_SMALL, angle3);
    Servo_SetAngle(SERVO_GRIPPER, angle4);
}

/**
  * @brief  直接设置舵机PWM脉宽值 (高级用法)
  * @param  id:    舵机编号
  * @param  pulse: 脉宽值 500-2500
  * @retval 无
  */
void Servo_SetPulse(ServoID_t id, uint16_t pulse)
{
    if (id >= SERVO_NUM) {
        return;
    }
    
    /* 限幅 */
    if (pulse < SERVO_PULSE_MIN) pulse = SERVO_PULSE_MIN;
    if (pulse > SERVO_PULSE_MAX) pulse = SERVO_PULSE_MAX;
    
    /* 反向计算角度保存 */
    s_servoAngles[id] = (uint8_t)((pulse - SERVO_PULSE_MIN) * 180 / 2000);
    
    __HAL_TIM_SET_COMPARE(&SERVO_TIM, s_servoChannels[id], pulse);
}

/**
  * @brief  舵机平滑转动 (从起始角度到目标角度)
  * @param  id:           舵机编号
  * @param  startAngle:   起始角度
  * @param  endAngle:     目标角度
  * @param  stepDelayMs:  每步延时(毫秒)，控制转动速度
  * @retval 无
  * @note   建议stepDelayMs 10-50ms
  */
void Servo_Sweep(ServoID_t id, uint8_t startAngle, uint8_t endAngle, uint16_t stepDelayMs)
{
    int8_t step;
    uint8_t currentAngle;
    
    if (id >= SERVO_NUM) {
        return;
    }
    
    /* 确定步进方向 */
    step = (startAngle < endAngle) ? 1 : -1;
    
    currentAngle = startAngle;
    
    while (1) {
        Servo_SetAngle(id, currentAngle);
        osDelay(stepDelayMs);
        
        if (currentAngle == endAngle) {
            break;
        }
        
        currentAngle += step;
        
        /* 防止越界 */
        if ((step > 0 && currentAngle > endAngle) ||
            (step < 0 && currentAngle < endAngle)) {
            currentAngle = endAngle;
        }
    }
}

/**
  * @brief  舵机从0度转到180度
  * @param  id:           舵机编号
  * @param  stepDelayMs:  每步延时(毫秒)
  * @retval 无
  */
void Servo_Sweep_0To180(ServoID_t id, uint16_t stepDelayMs)
{
    Servo_Sweep(id, 0, 180, stepDelayMs);
}

/**
  * @brief  舵机从180度转到0度
  * @param  id:           舵机编号
  * @param  stepDelayMs:  每步延时(毫秒)
  * @retval 无
  */
void Servo_Sweep_180To0(ServoID_t id, uint16_t stepDelayMs)
{
    Servo_Sweep(id, 180, 0, stepDelayMs);
}

/**
  * @brief  舵机往返转动指定次数
  * @param  id:           舵机编号
  * @param  cycles:       往返次数
  * @param  stepDelayMs:  每步延时(毫秒)
  * @retval 无
  * @example Servo_Sweep_Cycle(SERVO_BASE, 3, 20); // 底座往返3次
  */
void Servo_Sweep_Cycle(ServoID_t id, uint8_t cycles, uint16_t stepDelayMs)
{
    uint8_t i;
    
    for (i = 0; i < cycles; i++) {
        Servo_Sweep_0To180(id, stepDelayMs);
        osDelay(200);  /* 停顿一下 */
        Servo_Sweep_180To0(id, stepDelayMs);
        osDelay(200);
    }
}

/**
  * @brief  重置所有舵机到中间位置(90度)
  * @param  无
  * @retval 无
  */
void Servo_ResetAll(void)
{
    Servo_SetAngleAll(90, 90, 90, 90);
}

/**
  * @brief  获取舵机当前角度
  * @param  id: 舵机编号
  * @retval 当前角度 0-180
  */
uint8_t Servo_GetAngle(ServoID_t id)
{
    if (id >= SERVO_NUM) {
        return 0;
    }
    return s_servoAngles[id];
}
