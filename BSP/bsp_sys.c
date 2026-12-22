/**
  * @file  bsp_sys.c
  * @brief 板级底座统一初始化、毫秒时基与安全停机实现
  */

/* Includes */
#include "bsp_sys.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_led.h"
#include "bsp_pwm.h"
#include "foc_port.h"
#include "main.h"

/* 私有宏定义 */
#define BSP_STARTUP_SETTLE_MS 20U /*!< 上电稳定等待时间：覆盖编码器 16 ms 建立与运放偏置稳定 (ms) */
#define BSP_INIT_ERR_LED_R 600U /*!< 初始化失败时的红灯报警亮度 */

/* 对外函数 */

/**
  * @brief  按硬件依赖时序初始化电机与基础交互底座
  * @note   通信外设（UART/RS485/CAN）由对应组件按需启动，不在此处开启
  * @retval true 底座与 ADC 零偏校准全部就绪；false ADC 校准失败
  */
bool Bsp_Init(void)
{
    /* 1. 先就绪硬件 CORDIC，确保编码器线性化与数学库立即可用 */
    FOC_Port_MathInit();

    /* 2. 初始化基础人机外设（RGB 状态灯与板载按键 GPIO） */
    Bsp_Led_Init();
    Bsp_Gpio_Init();

    /* 3. 启动编码器 SPI 与 TIM8 PWM 载波（功率级门极保持锁存关断） */
    Bsp_Encoder_Init();
    Bsp_PWM_Init();

    /* 4. 等待模拟前端与磁编码器建立稳定，再执行双 ADC 零电流偏置校准 */
    Bsp_DelayMs(BSP_STARTUP_SETTLE_MS);
    if (!Bsp_ADC_Init())
    {
        Bsp_Led_SetRGB(BSP_INIT_ERR_LED_R, 0U, 0U);
        return false;
    }

    return true;
}

/**
  * @brief  读取系统启动以来的毫秒计数
  * @retval 系统滴答计数 (ms)
  */
uint32_t Bsp_GetTickMs(void)
{
    return HAL_GetTick();
}

/**
  * @brief 阻塞延时指定毫秒（仅限初始化或非实时上下文调用）
  * @param delay_ms 延时时长 (ms)
  */
void Bsp_DelayMs(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}

/**
  * @brief 严重异常停机：强制关断三相功率级并进入死循环保护
  */
void Bsp_Panic(void)
{
    Bsp_PWM_Disable();
    Error_Handler();
}
