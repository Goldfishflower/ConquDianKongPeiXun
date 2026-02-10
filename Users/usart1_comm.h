/**
  ******************************************************************************
  * @file    usart1_comm.h
  * @brief   USART1 串口通信驱动头文件
  *          提供数据收发、环形缓冲区管理功能
  *          适用于 STM32F407ZGT + HAL库
  ******************************************************************************
  * @attention
  * 
  * 使用前需确保CubeMX已配置USART1并使能中断
  * 
  ******************************************************************************
  */

#ifndef __USART1_COMM_H__
#define __USART1_COMM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================== 头文件包含 ========================================== */
#include "stm32f4xx_hal.h"      /* HAL库核心头文件 */
#include "usart.h"              /* CubeMX生成的USART1初始化声明 */
#include <string.h>             /* 字符串操作函数 */
#include <stdbool.h>            /* bool类型支持 */

/* ========================================== 宏定义 ========================================== */

/* ----- 缓冲区大小配置 ----- */
#define USART1_RX_BUF_SIZE      256     /* 接收缓冲区大小 (字节) */
#define USART1_TX_BUF_SIZE      256     /* 发送缓冲区大小 (字节) */
#define USART1_RX_FRAME_SIZE    64      /* 单帧数据最大长度 */

/* ----- 功能使能开关 ----- */
#define USART1_USE_IDLE_IT      1       /* 1:使能空闲中断接收  0:仅使用普通中断 */

/* ----- 帧格式定义 (可根据需要修改) ----- */
#define USART1_FRAME_HEAD       0xAA    /* 帧头标识 */
#define USART1_FRAME_TAIL       0x55    /* 帧尾标识 */

/* ========================================== 数据类型定义 ========================================== */

/**
 * @brief 环形缓冲区结构体
 */
typedef struct {
    uint8_t  buf[USART1_RX_BUF_SIZE];   /* 缓冲区数组 */
    uint16_t head;                      /* 写入位置索引 */
    uint16_t tail;                      /* 读取位置索引 */
    uint16_t count;                     /* 当前数据数量 */
} USART1_RingBuf_t;

/**
 * @brief 接收状态结构体
 */
typedef struct {
    uint8_t  frameBuf[USART1_RX_FRAME_SIZE];  /* 当前帧数据缓冲区 */
    uint16_t frameLen;                        /* 当前帧长度 */
    uint8_t  isFrameReady;                    /* 帧接收完成标志: 1=完成 */
} USART1_RxStatus_t;

/**
 * @brief 接收回调函数类型
 * @param data  接收到的数据指针
 * @param len   数据长度
 */
typedef void (*USART1_RxCallback_t)(uint8_t *data, uint16_t len);

/* ========================================== 外部变量声明 ========================================== */

extern USART1_RingBuf_t  g_usart1_rxBuf;        /* 接收环形缓冲区 */
extern USART1_RxStatus_t g_usart1_rxStatus;     /* 接收状态 */

/* ========================================== 函数声明 ========================================== */

/* ----- 初始化函数 ----- */
void USART1_Comm_Init(void);

/* ----- 数据发送函数 ----- */
void USART1_SendByte(uint8_t byte);
void USART1_SendData(uint8_t *data, uint16_t len);
void USART1_SendString(char *str);
void USART1_Printf(const char *format, ...);

/* ----- 数据接收函数 ----- */
uint16_t USART1_GetRxCount(void);
uint16_t USART1_ReadData(uint8_t *buf, uint16_t len);
bool USART1_GetFrame(uint8_t *buf, uint16_t *len);

/* ----- 中断处理相关 ----- */
void USART1_RxIdleCallback(void);
void USART1_SetRxCallback(USART1_RxCallback_t callback);

/* ----- 调试辅助函数 ----- */
void USART1_RxBuf_Reset(void);
void USART1_ShowBufStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART1_COMM_H__ */
