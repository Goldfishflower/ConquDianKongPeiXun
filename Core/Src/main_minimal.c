/* 最小化测试版本 - 用于排查 HardFault */

#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

#include "usart1_comm.h"
#include "cmsis_os.h"

/* 简单延时 */
static void delay_ms(uint32_t ms)
{
    volatile uint32_t i, j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 8400; j++);
    }
}

/* 测试任务1 - LED闪烁或串口输出 */
void TestTask1(void *argument)
{
    (void)argument;
    for(;;) {
        USART1_SendString("[Task1] Running\r\n");
        osDelay(pdMS_TO_TICKS(1000));
    }
}

/* 测试任务2 - 命令处理 */
void TestTask2(void *argument)
{
    (void)argument;
    for(;;) {
        /* 简单的命令处理测试 */
        osDelay(pdMS_TO_TICKS(100));
    }
}

int main(void)
{
    /* HAL 初始化 */
    HAL_Init();
    SystemClock_Config();
    
    /* 外设初始化 */
    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_USART1_UART_Init();
    MX_TIM4_Init();
    MX_TIM5_Init();
    MX_I2C2_Init();
    
    /* 启动 PWM */
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);
    
    /* 初始化串口 */
    USART1_Comm_Init();
    delay_ms(100);
    
    USART1_SendString("\r\n=== FreeRTOS Minimal Test ===\r\n");
    USART1_SendString("SystemCoreClock: ");
    USART1_Printf("%d\r\n", (int)SystemCoreClock);
    
    /* 初始化 FreeRTOS */
    osKernelInitialize();
    
    /* 创建测试任务 */
    const osThreadAttr_t task1_attr = {
        .name = "Test1",
        .priority = osPriorityNormal,
        .stack_size = 1024
    };
    const osThreadAttr_t task2_attr = {
        .name = "Test2", 
        .priority = osPriorityNormal,
        .stack_size = 1024
    };
    
    osThreadNew(TestTask1, NULL, &task1_attr);
    osThreadNew(TestTask2, NULL, &task2_attr);
    
    USART1_SendString("Starting scheduler...\r\n");
    
    /* 启动调度器 */
    osKernelStart();
    
    /* 不应该到达这里 */
    while (1) {
        USART1_SendString("ERROR: Scheduler returned!\r\n");
        delay_ms(1000);
    }
}
