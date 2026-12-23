/**
  * @file bsp_sys.c
  * @brief 板级底座统一初始化、毫秒时基与严重异常安全停机实现
  * @note 将全部硬件上电依赖顺序集中在 Bsp_Init() 中，上层 APP 无需关心底层外设先后时序。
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
#define BSP_STARTUP_SETTLE_MS 20U /*!< 上电稳定等待时间：覆盖 VCE2755Q 16 ms 建立与电流运放偏置稳定 (ms) */
#define BSP_INIT_ERR_LED_R 600U /*!< 底座初始化失败（如 ADC 零偏异常）时的红灯常亮报警亮度 */

/* 对外函数 */

/**
  * @brief 按硬件物理依赖顺序初始化电机控制与基础交互底座
  * @note 1. 本函数执行完后，20 kHz 载波与 ADC 采样中断即开始运行，但功率级门极 DRV_PRE 仍保持安全关断；
  *       2. 串口等按需使用的调试外设由对应组件按需调用，不在此处强制启动。
  * @retval true 全部外设与双 ADC 零电流偏置校准就绪；false ADC 硬件或零偏校准失败
  */
bool Bsp_Init(void)
{
    /* 1. 最先配置硬件 CORDIC（Q31 正余弦模式），确保编码器线性化与 FOC 数学库立即可用 */
    FOC_Port_MathInit();

    /* 2. 初始化基础人机外设（RGB 状态灯默认熄灭，板载按键 GPIO 钩子就绪） */
    Bsp_LED_Init();
    Bsp_Gpio_Init();

    /* 3. 启动编码器 SPI 与 TIM8 20 kHz 中心对齐载波（注意：功率级驱动仍锁存关断，不会输出相电压） */
    Bsp_Encoder_Init();
    Bsp_PWM_Init();

    /* 4. 延时 20 ms 等待磁编码器与采样运放建立稳定，随后在零电流状态下执行双 ADC 零偏校准 */
    Bsp_DelayMs(BSP_STARTUP_SETTLE_MS);
    if (!Bsp_ADC_Init())
    {
        /* 校准失败点亮红灯提示硬件异常，交由上层进入 Bsp_Panic() 停机 */
        Bsp_LED_SetRGB(BSP_INIT_ERR_LED_R, 0U, 0U);
        return false;
    }

    return true;
}

/**
  * @brief 读取系统启动以来的毫秒滴答计数
  * @retval 系统单调递增毫秒计数，约 49.7 天回绕一次 (ms)
  */
uint32_t Bsp_GetTickMs(void)
{
    return HAL_GetTick();
}

/**
  * @brief 阻塞延时指定毫秒（仅限上电初始化或非实时上下文调用，严禁在中断中调用）
  * @param delay_ms 延时时长 (ms)
  */
void Bsp_DelayMs(uint32_t delay_ms)
{
    HAL_Delay(delay_ms);
}

/**
  * @brief 严重异常停机：先强制拉低门极关断三相功率级，再进入 HAL Error_Handler() 死循环
  */
void Bsp_Panic(void)
{
    Bsp_PWM_Disable();
    Error_Handler();
}
