/**
  * @file bsp_gpio.c
  * @brief 板级通用 GPIO 逻辑电平读取实现（表驱动隔离物理引脚与有效极性）
  * @note 将“端口/引脚号/低电平有效”收口在映射表 pin_map 中，上层组件只关心逻辑真假，
  *       后续换板修改按键引脚或上下拉极性时只需改此表，无需改动 Modules/Key。
  */

/* Includes */
#include "bsp_gpio.h"
#include "main.h"

/* 私有类型与引脚映射表 */
typedef struct
{
    GPIO_TypeDef *port; /*!< STM32 GPIO 端口基址 */
    uint16_t pin_mask; /*!< 引脚位掩码 */
    bool active_low; /*!< 有效电平极性：true 表示按键接地（低电平有效），false 表示高电平有效 */
} BspPinMap_t;

/* JF-探索者 V1.1 板载按键均为内部上拉、按下接地（低电平有效） */
static const BspPinMap_t pin_map[BSP_PIN_COUNT] =
{
    [BSP_PIN_KEY1] = { KEY1_GPIO_Port, KEY1_Pin, true },
    [BSP_PIN_KEY2] = { KEY2_GPIO_Port, KEY2_Pin, true }
};

/* 对外函数 */

/**
  * @brief 板级 GPIO 初始化入口
  * @note 引脚模式、上下拉与速度已在 CubeMX MX_GPIO_Init() 中完成，此处保留空钩子以便移植到非 CubeMX 平台
  */
void Bsp_Gpio_Init(void)
{
}

/**
  * @brief 读取指定引脚的逻辑有效状态（已按映射表自动翻转低电平有效极性）
  * @param pin 板级逻辑引脚编号
  * @retval true 处于逻辑有效态（如按键已按下）；false 未激活或引脚编号越界
  */
bool Bsp_Gpio_ReadActive(BspPinId_t pin)
{
    /* 越界防御，防止非法枚举下标访问 pin_map 越界 */
    if (pin >= BSP_PIN_COUNT)
    {
        return false;
    }

    /* 先读取物理电平，再依据 active_low 转换为“true = 有效”的统一逻辑语义 */
    bool raw_high = (HAL_GPIO_ReadPin(pin_map[pin].port, pin_map[pin].pin_mask) == GPIO_PIN_SET);

    return pin_map[pin].active_low ? !raw_high : raw_high;
}
