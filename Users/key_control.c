/**
  ******************************************************************************
  * @file    key_control.c
  * @brief   按键控制实现
  *          支持短按、长按、双击检测
  *          可绑定自定义功能函数
  ******************************************************************************
  */

#include "key_control.h"
#include "usart1_comm.h"
#include "motion_planner.h"
#include "arm_control.h"
#include "mpu6050_i2c2.h"  /* for MPU6050 init */
#include "cmsis_os.h"    /* for osDelay */

#define WHEEL_PERIMETER_MM  125.66f  /* 轮子周长 mm */

/* 按键状态结构体 */
typedef struct {
    GPIO_TypeDef *gpio;
    uint16_t pin;
    GPIO_PinState activeLevel;
    uint8_t pressCount;         /* 按下计数(消抖) */
    uint8_t releaseCount;       /* 释放计数 */
    bool isPressed;             /* 当前是否按下 */
    bool isLongPressed;         /* 是否已触发长按 */
    uint32_t pressTime;         /* 按下时刻 */
    uint32_t lastReleaseTime;   /* 上次释放时刻 */
    KeyEvent_t event;           /* 事件 */
    
    /* 绑定的功能函数 */
    void (*shortFunc)(void);
    void (*longFunc)(void);
    
    /* 功能参数 */
    KeyFuncParam_t funcParam;
} KeyState_t;

/* 按键状态表 */
static KeyState_t s_keys[KEY_NUM] = {
    {KEY1_GPIO, KEY1_PIN, KEY1_ACTIVE, 0, 0, false, false, 0, 0, KEY_EVENT_NONE, NULL, NULL},
    {KEY2_GPIO, KEY2_PIN, KEY2_ACTIVE, 0, 0, false, false, 0, 0, KEY_EVENT_NONE, NULL, NULL},
    {KEY3_GPIO, KEY3_PIN, KEY3_ACTIVE, 0, 0, false, false, 0, 0, KEY_EVENT_NONE, NULL, NULL},
    {KEY4_GPIO, KEY4_PIN, KEY4_ACTIVE, 0, 0, false, false, 0, 0, KEY_EVENT_NONE, NULL, NULL},
    {KEY5_GPIO, KEY5_PIN, KEY5_ACTIVE, 0, 0, false, false, 0, 0, KEY_EVENT_NONE, NULL, NULL}
};

/* 扫描周期 ms */
#define KEY_SCAN_INTERVAL   10

/* 按键功能名称（用于显示） */
static const char *s_keyNames[KEY_NUM] = {
    "KEY1(PA15)", 
    "KEY2(PB0)", 
    "KEY3(PB1)",
    "KEY4(PC0)",
    "KEY5(PC1)"
};
static const char *s_funcNames[KEY_NUM] = {"None", "None", "None", "None", "None"};

/* 
 * 执行往返任务序列：
 * 1. 初始化MPU6050，确定方位
 * 2. 向前走15轮 → 右转90° → 夹取 → 右转90° → 向前走15轮
 * 3. 回程：后退15轮 → 左转90° → 放下 → 左转90° → 后退15轮
 * 使用MPU6050辅助方位校准
 */
static void Key_ExecuteAutoSequence(KeyID_t key)
{
    const uint8_t speed = 25;      /* 前进速度25% */
    const uint8_t turnSpeed = 20;  /* 转向速度20% */
    const float fwdDist = 15.0f * WHEEL_PERIMETER_MM;  /* 15轮 = 1885mm */
    
    USART1_Printf("\r\n========================================\r\n");
    USART1_Printf("[KEY%d] Auto Round-Trip Mission\r\n", key+1);
    USART1_Printf("========================================\r\n");
    
    /* 初始化 MPU6050 */
    USART1_Printf("[INIT] MPU6050 initializing...\r\n");
    if (!MPU6050_I2C2_Init()) {
        USART1_Printf("[ERROR] MPU6050 init failed!\r\n");
        return;
    }
    USART1_Printf("[INIT] MPU6050 OK\r\n");
    
    /* 10秒校准时间，让用户确认方位 */
    USART1_Printf("[CALIB] Keep car still for 1 sec...\r\n");
    osDelay(1000);
    Heading_Reset();  /* 重置航向角为0 */
    USART1_Printf("[CALIB] Heading zeroed. Current=0 deg (Front)\r\n");
    USART1_Printf("[CALIB] Ready! Fwd=0, Right=90, Back=180, Left=270\r\n");
    
    /* ===== 去程 ===== */
    USART1_Printf("[Phase1] Go to pick location...\r\n");
    
    /* 1. 向前走15轮 */
    Task_Add(TASK_FORWARD, fwdDist, speed);
    
    /* 2. 右转90度（准备夹取） */
    Task_Add(TASK_TURN_RIGHT, 90.0f, turnSpeed);
    
    /* 3. 机械臂放下并夹取 */
    Task_Add(TASK_ARM_POSE, ARM_TASK_PICK, 0);   /* 放下到夹取位置 */
    Task_Add(TASK_ARM_DELAY, 800, 0);
    Task_Add(TASK_ARM_GRIP, ARM_TASK_CLOSE, 0);  /* 夹紧 */
    Task_Add(TASK_ARM_DELAY, 500, 0);
    Task_Add(TASK_ARM_POSE, ARM_TASK_READY, 0);  /* 抬起 */
    Task_Add(TASK_ARM_DELAY, 500, 0);
    
    /* 4. 右转90度（转向下一个目标） */
    Task_Add(TASK_TURN_RIGHT, 90.0f, turnSpeed);
    
    /* 5. 向前走15轮 */
    Task_Add(TASK_FORWARD, fwdDist, speed);
    
    /* ===== 回程 ===== */
    USART1_Printf("[Phase2] Return to start...\r\n");
    
    /* 6. 后退15轮（使用后退任务） */
    Task_Add(TASK_BACKWARD, fwdDist, speed);
    
    /* 7. 左转90度（准备放下） */
    Task_Add(TASK_TURN_LEFT, 90.0f, turnSpeed);
    
    /* 8. 机械臂放下物品 */
    Task_Add(TASK_ARM_POSE, ARM_TASK_PICK, 0);   /* 到放下位置 */
    Task_Add(TASK_ARM_DELAY, 800, 0);
    Task_Add(TASK_ARM_GRIP, ARM_TASK_OPEN, 0);   /* 松开 */
    Task_Add(TASK_ARM_DELAY, 500, 0);
    Task_Add(TASK_ARM_POSE, ARM_TASK_READY, 0);  /* 抬起 */
    Task_Add(TASK_ARM_DELAY, 500, 0);
    
    /* 9. 左转90度（转向回程方向） */
    Task_Add(TASK_TURN_LEFT, 90.0f, turnSpeed);
    
    /* 10. 后退15轮回到起点 */
    Task_Add(TASK_BACKWARD, fwdDist, speed);
    
    /* 11. 折叠机械臂 */
    Task_Add(TASK_ARM_POSE, ARM_TASK_FOLD, 0);
    
    /* 12. 停止 */
    Task_Add(TASK_STOP, 500, 0);
    
    USART1_Printf("[KEY%d] Mission queued:\r\n", key+1);
    USART1_Printf("  Go:  Fwd15->R90->Pick->R90->Fwd15\r\n");
    USART1_Printf("  Back: Back15->L90->Place->L90->Back15\r\n");
}

/* 执行带参数的功能 */
static void Key_ExecuteFunction(KeyID_t key)
{
    KeyFuncParam_t *param = &s_keys[key].funcParam;
    
    switch (param->type) {
        case KEY_FUNC_FORWARD:
            Task_Forward(param->param1 * 10, (uint8_t)param->param2);  /* cm转mm */
            USART1_Printf("[KEY%d] Fwd %.1fcm\r\n", key+1, param->param1);
            break;
        case KEY_FUNC_BACKWARD:
            Task_Backward(param->param1 * 10, (uint8_t)param->param2);  /* cm转mm */
            USART1_Printf("[KEY%d] Back %.1fcm\r\n", key+1, param->param1);
            break;
        case KEY_FUNC_TURN_LEFT:
            Task_TurnLeft(param->param1, (uint8_t)param->param2);
            USART1_Printf("[KEY%d] Left %.1f deg\r\n", key+1, param->param1);
            break;
        case KEY_FUNC_TURN_RIGHT:
            Task_TurnRight(param->param1, (uint8_t)param->param2);
            USART1_Printf("[KEY%d] Right %.1f deg\r\n", key+1, param->param1);
            break;
        case KEY_FUNC_GRIP_CLOSE:
            Arm_GripClose();
            USART1_Printf("[KEY%d] Close\r\n", key+1);
            break;
        case KEY_FUNC_GRIP_OPEN:
            Arm_GripOpen();
            USART1_Printf("[KEY%d] Open\r\n", key+1);
            break;
        case KEY_FUNC_ARM_DOWN:
            Arm_MoveForward(80);  /* Arm down */
            USART1_Printf("[KEY%d] Arm down\r\n", key+1);
            break;
        case KEY_FUNC_ARM_UP:
            Arm_MoveForward(20);  /* Arm up */
            USART1_Printf("[KEY%d] Arm up\r\n", key+1);
            break;
        case KEY_FUNC_AUTO_SEQUENCE:
            Key_ExecuteAutoSequence(key);
            break;
        default:
            break;
    }
}

/**
  * @brief  按键初始化
  * @param  无
  * @retval 无
  */
void Key_Init(void)
{
    /* CubeMX已配置GPIO，这里只需要初始化状态 */
    for (int i = 0; i < KEY_NUM; i++) {
        s_keys[i].pressCount = 0;
        s_keys[i].releaseCount = 0;
        s_keys[i].isPressed = false;
        s_keys[i].isLongPressed = false;
        s_keys[i].event = KEY_EVENT_NONE;
        s_keys[i].shortFunc = NULL;
        s_keys[i].longFunc = NULL;
    }
}

/**
  * @brief  获取按键名称
  * @param  key: 按键ID
  * @retval 按键名称字符串
  */
const char* Key_GetName(KeyID_t key)
{
    if (key >= KEY_NUM) return "Unknown";
    return s_keyNames[key];
}

/**
  * @brief  获取按键功能名称
  * @param  key: 按键ID
  * @retval 功能名称字符串
  */
const char* Key_GetFuncName(KeyID_t key)
{
    if (key >= KEY_NUM) return "Unknown";
    return s_funcNames[key];
}

/**
  * @brief  设置按键功能名称
  * @param  key: 按键ID
  * @param  name: 功能名称
  * @retval 无
  */
void Key_SetFuncName(KeyID_t key, const char* name)
{
    if (key >= KEY_NUM || name == NULL) return;
    s_funcNames[key] = name;
}

/**
  * @brief  打印按键状态
  * @param  无
  * @retval 无
  */
void Key_PrintStatus(void)
{
    USART1_SendString("\r\n========== Key Status ==========\r\n");
    for (int i = 0; i < KEY_NUM; i++) {
        USART1_Printf("%s: %s\r\n", 
                      Key_GetName((KeyID_t)i),
                      Key_IsPressed((KeyID_t)i) ? "[PRESSED]" : "Released");
        USART1_Printf("  Func: %s\r\n", Key_GetFuncName((KeyID_t)i));
    }
    USART1_SendString("==============================\r\n");
}

/**
  * @brief  读取按键原始状态
  * @param  key: 按键ID
  * @retval true:按下 false:释放
  */
static bool Key_ReadRaw(KeyID_t key)
{
    if (key >= KEY_NUM) return false;
    
    GPIO_PinState state = HAL_GPIO_ReadPin(s_keys[key].gpio, s_keys[key].pin);
    return (state == s_keys[key].activeLevel);
}

/**
  * @brief  按键扫描 (需在主循环中每10ms调用)
  * @param  无
  * @retval 无
  */
void Key_Scan(void)
{
    static uint32_t lastScanTime = 0;
    uint32_t now = HAL_GetTick();
    
    /* 定时扫描 */
    if (now - lastScanTime < KEY_SCAN_INTERVAL) return;
    lastScanTime = now;
    
    for (int i = 0; i < KEY_NUM; i++) {
        KeyState_t *key = &s_keys[i];
        bool rawPressed = Key_ReadRaw((KeyID_t)i);
        
        /* 消抖处理 */
        if (rawPressed) {
            key->pressCount++;
            key->releaseCount = 0;
            
            if (key->pressCount >= 3 && !key->isPressed) {  /* 30ms消抖 */
                key->isPressed = true;
                key->pressTime = now;
                key->isLongPressed = false;
            }
            
            /* 长按检测 */
            if (key->isPressed && !key->isLongPressed) {
                if (now - key->pressTime >= KEY_LONG_TIME) {
                    key->isLongPressed = true;
                    key->event = KEY_EVENT_LONG;
                    /* 执行长按功能 */
                    if (key->longFunc) key->longFunc();
                }
            }
        } else {
            key->releaseCount++;
            
            if (key->releaseCount >= 3 && key->isPressed) {  /* 释放消抖 */
                key->isPressed = false;
                /* uint32_t pressDuration = now - key->pressTime; */
                
                /* 如果已经触发长按，忽略短按 */
                if (!key->isLongPressed) {
                    /* 双击检测 */
                    if (now - key->lastReleaseTime < KEY_DOUBLE_TIME) {
                        key->event = KEY_EVENT_DOUBLE;
                    } else {
                        key->event = KEY_EVENT_SHORT;
                        /* 执行短按功能 - 支持传统回调或参数化功能 */
                        if (key->shortFunc) {
                            key->shortFunc();
                        } else if (key->funcParam.type != KEY_FUNC_NONE) {
                            Key_ExecuteFunction((KeyID_t)i);
                        }
                    }
                }
                
                key->lastReleaseTime = now;
            }
            key->pressCount = 0;
        }
    }
}

/**
  * @brief  获取按键事件
  * @param  key: 按键ID
  * @retval 按键事件类型，读取后自动清除
  */
KeyEvent_t Key_GetEvent(KeyID_t key)
{
    if (key >= KEY_NUM) return KEY_EVENT_NONE;
    
    KeyEvent_t event = s_keys[key].event;
    s_keys[key].event = KEY_EVENT_NONE;  /* 清除事件 */
    return event;
}

/**
  * @brief  检查按键是否正被按下
  * @param  key: 按键ID
  * @retval true:按下中 false:释放
  */
bool Key_IsPressed(KeyID_t key)
{
    if (key >= KEY_NUM) return false;
    return s_keys[key].isPressed;
}

/**
  * @brief  绑定按键功能
  * @param  key: 按键ID
  * @param  shortFunc: 短按回调函数
  * @param  longFunc: 长按回调函数
  * @retval 无
  */
void Key_SetFunction(KeyID_t key, void (*shortFunc)(void), void (*longFunc)(void))
{
    if (key >= KEY_NUM) return;
    s_keys[key].shortFunc = shortFunc;
    s_keys[key].longFunc = longFunc;
}

/**
  * @brief  设置带参数的功能
  * @param  key: 按键ID
  * @param  type: 功能类型
  * @param  param1: 参数1（距离cm/角度）
  * @param  param2: 参数2（速度）
  * @retval 无
  */
void Key_SetParamFunction(KeyID_t key, KeyFuncType_t type, float param1, float param2)
{
    if (key >= KEY_NUM) return;
    
    s_keys[key].funcParam.type = type;
    s_keys[key].funcParam.param1 = param1;
    s_keys[key].funcParam.param2 = param2;
    
    /* 设置通用执行函数 */
    s_keys[key].shortFunc = NULL;  /* 使用参数方式 */
}

/**
  * @brief  获取功能参数
  * @param  key: 按键ID
  * @retval 功能参数指针
  */
KeyFuncParam_t* Key_GetFuncParam(KeyID_t key)
{
    if (key >= KEY_NUM) return NULL;
    return &s_keys[key].funcParam;
}
