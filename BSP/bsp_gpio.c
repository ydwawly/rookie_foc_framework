/**
  * @file  bsp_gpio.c
  * @brief 板级通用 GPIO 表驱动实现
  */

/* Includes */
#include "bsp_gpio.h"
#include "main.h"

/* 私有类型与引脚映射表 */
typedef struct
{
    GPIO_TypeDef *port; /*!< STM32 GPIO 端口基址 */
    uint16_t pin_mask; /*!< 引脚位掩码 */
    bool active_low; /*!< 有效电平极性：true 为低电平有效 */
} BspPinMap_t;

static const BspPinMap_t pin_map[BSP_PIN_COUNT] =
{
    [BSP_PIN_KEY1] = { KEY1_GPIO_Port, KEY1_Pin, true },
    [BSP_PIN_KEY2] = { KEY2_GPIO_Port, KEY2_Pin, true }
};

/* 对外函数 */

/**
  * @brief 板级 GPIO 初始化入口
  * @note  引脚方向与上下拉已在 CubeMX MX_GPIO_Init() 中完成，此处保留跨平台钩子
  */
void Bsp_Gpio_Init(void)
{
}

/**
  * @brief  读取指定引脚的原始物理电平
  * @param  pin 板级引脚编号
  * @retval true 高电平；false 低电平或引脚编号非法
  */
bool Bsp_Gpio_ReadRaw(BspPinId_t pin)
{
    if (pin >= BSP_PIN_COUNT)
    {
        return false;
    }

    return (HAL_GPIO_ReadPin(pin_map[pin].port, pin_map[pin].pin_mask) == GPIO_PIN_SET);
}

/**
  * @brief  读取指定引脚的逻辑有效状态（已自动屏蔽低电平有效极性）
  * @param  pin 板级引脚编号
  * @retval true 处于有效态（如按键按下）；false 未激活或引脚编号非法
  */
bool Bsp_Gpio_ReadActive(BspPinId_t pin)
{
    if (pin >= BSP_PIN_COUNT)
    {
        return false;
    }

    bool raw_high = Bsp_Gpio_ReadRaw(pin);

    return pin_map[pin].active_low ? !raw_high : raw_high;
}

/**
  * @brief 设置指定输出引脚的物理电平
  * @param pin 板级引脚编号
  * @param is_high true 输出高电平；false 输出低电平
  */
void Bsp_Gpio_Write(BspPinId_t pin, bool is_high)
{
    if (pin >= BSP_PIN_COUNT)
    {
        return;
    }

    HAL_GPIO_WritePin(pin_map[pin].port, pin_map[pin].pin_mask,is_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
  * @brief 翻转指定输出引脚的物理电平
  * @param pin 板级引脚编号
  */
void Bsp_Gpio_Toggle(BspPinId_t pin)
{
    if (pin >= BSP_PIN_COUNT)
    {
        return;
    }

    HAL_GPIO_TogglePin(pin_map[pin].port, pin_map[pin].pin_mask);
}
