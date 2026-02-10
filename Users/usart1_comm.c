/**
  ******************************************************************************
  * @file    usart1_comm.c
  * @brief   USART1 串口通信驱动实现 - 最小化版本
  ******************************************************************************
  */

#include "usart1_comm.h"
#include <stdarg.h>
#include <stdio.h>

/* 环形缓冲区 */
USART1_RingBuf_t  g_usart1_rxBuf = {0};
static uint8_t    g_usart1_rxTemp;
static char       s_printfBuf[USART1_TX_BUF_SIZE];
static USART1_RxCallback_t s_rxCallback = NULL;

/* 环形缓冲区操作 */
static void RingBuf_Write(USART1_RingBuf_t *ring, uint8_t data)
{
    if (ring->count >= USART1_RX_BUF_SIZE) {
        ring->tail = (ring->tail + 1) % USART1_RX_BUF_SIZE;
    } else {
        ring->count++;
    }
    ring->buf[ring->head] = data;
    ring->head = (ring->head + 1) % USART1_RX_BUF_SIZE;
}

static uint8_t RingBuf_Read(USART1_RingBuf_t *ring, uint8_t *data)
{
    if (ring->count == 0) {
        return 0;
    }
    *data = ring->buf[ring->tail];
    ring->tail = (ring->tail + 1) % USART1_RX_BUF_SIZE;
    ring->count--;
    return 1;
}

static uint16_t RingBuf_Count(const USART1_RingBuf_t *ring)
{
    return ring->count;
}

/* 初始化 */
void USART1_Comm_Init(void)
{
    memset(&g_usart1_rxBuf, 0, sizeof(g_usart1_rxBuf));
    HAL_UART_Receive_IT(&huart1, &g_usart1_rxTemp, 1);
    USART1_SendString("\r\n[USART1] Init OK\r\n");
}

/* 发送 */
void USART1_SendByte(uint8_t byte)
{
    HAL_UART_Transmit(&huart1, &byte, 1, HAL_MAX_DELAY);
}

void USART1_SendData(uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) return;
    HAL_UART_Transmit(&huart1, data, len, HAL_MAX_DELAY);
}

void USART1_SendString(char *str)
{
    if (str == NULL) return;
    HAL_UART_Transmit(&huart1, (uint8_t *)str, strlen(str), HAL_MAX_DELAY);
}

void USART1_Printf(const char *format, ...)
{
    va_list ap;
    uint16_t len;
    
    if (format == NULL) return;
    
    va_start(ap, format);
    vsprintf(s_printfBuf, format, ap);
    va_end(ap);
    
    len = strlen(s_printfBuf);
    if (len > USART1_TX_BUF_SIZE - 1) {
        len = USART1_TX_BUF_SIZE - 1;
    }
    HAL_UART_Transmit(&huart1, (uint8_t *)s_printfBuf, len, HAL_MAX_DELAY);
}

/* 接收 */
uint16_t USART1_GetRxCount(void)
{
    return RingBuf_Count(&g_usart1_rxBuf);
}

uint16_t USART1_ReadData(uint8_t *buf, uint16_t len)
{
    uint16_t i = 0;
    uint8_t data;
    
    if (buf == NULL || len == 0) return 0;
    
    while (i < len && RingBuf_Read(&g_usart1_rxBuf, &data)) {
        buf[i++] = data;
    }
    return i;
}

/* 中断回调 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        RingBuf_Write(&g_usart1_rxBuf, g_usart1_rxTemp);
        if (s_rxCallback != NULL) {
            s_rxCallback(&g_usart1_rxTemp, 1);
        }
        HAL_UART_Receive_IT(&huart1, &g_usart1_rxTemp, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        HAL_UART_Receive_IT(&huart1, &g_usart1_rxTemp, 1);
    }
}

void USART1_SetRxCallback(USART1_RxCallback_t callback)
{
    s_rxCallback = callback;
}

void USART1_RxBuf_Reset(void)
{
    g_usart1_rxBuf.head = 0;
    g_usart1_rxBuf.tail = 0;
    g_usart1_rxBuf.count = 0;
    memset(g_usart1_rxBuf.buf, 0, USART1_RX_BUF_SIZE);
}
