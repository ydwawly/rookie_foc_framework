/**
  * @file  key.c
  * @brief 板载按键组件实现（基于 hold_ms 累计时长的极简扫描）
  */

/* Includes */
#include "key.h"
#include "bsp_gpio.h"
#include "bsp_sys.h"
#include <stdint.h>

/* 私有宏与类型 */
#define KEY_SCAN_MS 10U /*!< 按键扫描周期 (ms) */
#define KEY_DEBOUNCE_MS 20U /*!< 有效短按最小按住时长，滤除机械抖动 (ms) */
#define KEY_LONG_PRESS_MS 1000U /*!< 长按触发阈值 (ms) */

typedef struct
{
    BspPinId_t pin; /*!< 绑定的板级 GPIO 引脚 */
    uint16_t hold_ms; /*!< 当前连续按住时长 (ms) */
    KeyEvent_t event; /*!< 待消费的按键事件 */
} KeyObj_t;

/* 私有变量 */
static uint32_t key_last_scan_ms = 0U; /*!< 上次扫描时刻 (ms) */
static KeyObj_t key_objs[KEY_ID_COUNT] =
{
    [KEY_ID_1] = { .pin = BSP_PIN_KEY1 },
    [KEY_ID_2] = { .pin = BSP_PIN_KEY2 }
};

/* 对外函数 */

/**
  * @brief 初始化按键状态（上电若已按住，则屏蔽松手短按以防误启动）
  */
void Mod_Key_Init(void)
{
    key_last_scan_ms = Bsp_GetTickMs();

    for (uint32_t i = 0U; i < (uint32_t)KEY_ID_COUNT; i++)
    {
        bool pressed = Bsp_Gpio_ReadActive(key_objs[i].pin);

        key_objs[i].hold_ms = pressed ? KEY_LONG_PRESS_MS : 0U;
        key_objs[i].event = KEY_EVENT_NONE;
    }
}

/**
  * @brief 按键周期轮询（内部自带 10 ms 门控，可在主循环直接调用）
  */
void Mod_Key_Poll(void)
{
    uint32_t now_ms = Bsp_GetTickMs();

    if ((now_ms - key_last_scan_ms) < KEY_SCAN_MS)
    {
        return;
    }

    key_last_scan_ms = now_ms;

    for (uint32_t i = 0U; i < (uint32_t)KEY_ID_COUNT; i++)
    {
        KeyObj_t *k = &key_objs[i];

        if (Bsp_Gpio_ReadActive(k->pin))
        {
            uint16_t prev_ms = k->hold_ms;

            if (k->hold_ms < 60000U)
            {
                k->hold_ms = (uint16_t)(k->hold_ms + KEY_SCAN_MS);
            }

            /* 仅在首次跨过长按阈值那一拍触发一次 */
            if (prev_ms < KEY_LONG_PRESS_MS && k->hold_ms >= KEY_LONG_PRESS_MS)
            {
                k->event = KEY_EVENT_LONG_PRESS;
            }
        }
        else
        {
            /* 介于消抖与长按之间松手 -> 判定为一次短按 */
            if (k->hold_ms >= KEY_DEBOUNCE_MS && k->hold_ms < KEY_LONG_PRESS_MS)
            {
                k->event = KEY_EVENT_CLICK;
            }

            k->hold_ms = 0U;
        }
    }
}

/**
  * @brief  读取并清除指定按键的挂起事件
  * @param  id 按键编号
  * @retval 按键事件类型；读取后自动清零
  */
KeyEvent_t Mod_Key_GetEvent(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return KEY_EVENT_NONE;
    }

    KeyEvent_t ev = key_objs[id].event;

    key_objs[id].event = KEY_EVENT_NONE;
    return ev;
}

/**
  * @brief  查询指定按键消抖后的当前按住状态
  * @param  id 按键编号
  * @retval true 稳定按住；false 松开或编号非法
  */
bool Mod_Key_IsPressed(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return false;
    }

    return (key_objs[id].hold_ms >= KEY_DEBOUNCE_MS);
}