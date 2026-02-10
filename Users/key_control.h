/**
  ******************************************************************************
  * @file    key_control.h
  * @brief   按键控制头文件
  *          三个按键：
  *            - KEY1: PA15, 按下接地(低电平), 上拉输入
  *            - KEY2: PB0,  按下3.3V(高电平), 下拉输入
  *            - KEY3: PB1,  按下3.3V(高电平), 下拉输入
  ******************************************************************************
  */

#ifndef __KEY_CONTROL_H__
#define __KEY_CONTROL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/* 按键引脚定义 - 共5个按键 */
/* 原来的按键（PA15按不到，保留但可能不用） */
#define KEY1_PIN        GPIO_PIN_15
#define KEY1_GPIO       GPIOA
#define KEY1_ACTIVE     GPIO_PIN_RESET  /* 低电平有效 */

/* PB0-PB1 */
#define KEY2_PIN        GPIO_PIN_0
#define KEY2_GPIO       GPIOB
#define KEY2_ACTIVE     GPIO_PIN_SET     /* 高电平有效 */

#define KEY3_PIN        GPIO_PIN_1
#define KEY3_GPIO       GPIOB
#define KEY3_ACTIVE     GPIO_PIN_SET     /* 高电平有效 */

/* 新增按键 PC0-PC1 */
#define KEY4_PIN        GPIO_PIN_0
#define KEY4_GPIO       GPIOC
#define KEY4_ACTIVE     GPIO_PIN_SET     /* 高电平有效 */

#define KEY5_PIN        GPIO_PIN_1
#define KEY5_GPIO       GPIOC
#define KEY5_ACTIVE     GPIO_PIN_SET     /* 高电平有效 */

/* 按键长按时间定义 ms */
#define KEY_SHORT_TIME      50      /* 短按最小时间(消抖) */
#define KEY_LONG_TIME       800     /* 长按判定时间 */
#define KEY_DOUBLE_TIME     300     /* 双击间隔时间 */

/* 按键事件类型 */
typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT,       /* 短按 */
    KEY_EVENT_LONG,        /* 长按 */
    KEY_EVENT_DOUBLE       /* 双击 */
} KeyEvent_t;

/* 按键ID */
typedef enum {
    KEY_ID_1 = 0,   /* PA15 - 按不到，可不用 */
    KEY_ID_2,       /* PB0 */
    KEY_ID_3,       /* PB1 */
    KEY_ID_4,       /* PC0 - 新增 */
    KEY_ID_5,       /* PC1 - 新增 */
    KEY_NUM
} KeyID_t;

/* 按键功能类型 */
typedef enum {
    KEY_FUNC_NONE = 0,
    KEY_FUNC_FORWARD,       /* 前进指定距离 */
    KEY_FUNC_BACKWARD,      /* 后退指定距离 */
    KEY_FUNC_TURN_LEFT,     /* 左转指定角度 */
    KEY_FUNC_TURN_RIGHT,    /* 右转指定角度 */
    KEY_FUNC_GRIP_CLOSE,    /* 夹紧 */
    KEY_FUNC_GRIP_OPEN,     /* 放松 */
    KEY_FUNC_ARM_DOWN,      /* 下放机械臂 */
    KEY_FUNC_ARM_UP,        /* 抬起机械臂 */
    KEY_FUNC_AUTO_SEQUENCE, /* 自动执行完整序列 */
} KeyFuncType_t;

/* 按键功能参数结构体 */
typedef struct {
    KeyFuncType_t type;
    float param1;           /* 距离或角度 */
    float param2;           /* 速度 */
} KeyFuncParam_t;

/* 函数声明 */
void Key_Init(void);
void Key_Scan(void);
KeyEvent_t Key_GetEvent(KeyID_t key);
bool Key_IsPressed(KeyID_t key);

/* 功能绑定 - 传统方式 */
void Key_SetFunction(KeyID_t key, void (*shortFunc)(void), void (*longFunc)(void));

/* 功能绑定 - 带参数方式 */
void Key_SetParamFunction(KeyID_t key, KeyFuncType_t type, float param1, float param2);
KeyFuncParam_t* Key_GetFuncParam(KeyID_t key);

/* 状态显示 */
const char* Key_GetName(KeyID_t key);
const char* Key_GetFuncName(KeyID_t key);
void Key_SetFuncName(KeyID_t key, const char* name);
void Key_PrintStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* __KEY_CONTROL_H__ */
