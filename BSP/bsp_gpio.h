/**
  * @file  bsp_gpio.h
  * @brief 板级通用 GPIO 抽象（强类型枚举 ID + 有效电平屏蔽）
  */

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>

typedef enum
{
    BSP_PIN_KEY1 = 0U, /*!< PA8 按键 1（上拉输入，低电平有效） */
    BSP_PIN_KEY2, /*!< PB10 按键 2（上拉输入，低电平有效） */
    BSP_PIN_COUNT /*!< 已注册板级 GPIO 总数 */
} BspPinId_t;

void Bsp_Gpio_Init(void);
bool Bsp_Gpio_ReadActive(BspPinId_t pin);
bool Bsp_Gpio_ReadRaw(BspPinId_t pin);
void Bsp_Gpio_Write(BspPinId_t pin, bool is_high);
void Bsp_Gpio_Toggle(BspPinId_t pin);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_GPIO_H */
