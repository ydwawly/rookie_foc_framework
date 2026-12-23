/**
  * @file key.c
  * @brief 板载按键组件实现（基于 hold_ms 累计时长的极简消抖与短按/长按识别）
  * @note 设计要点：以 10 ms 固定节拍累计按住时长 hold_ms，无需复杂多状态机即可同时实现
  *       硬件消抖（20 ms）、单次短按（松手触发）与单次长按（按满 1000 ms 边沿触发）。
  */

/* Includes */
#include "key.h"
#include "bsp_gpio.h"
#include "bsp_sys.h"
#include <stdint.h>

/* 私有宏与类型 */
#define KEY_SCAN_MS 10U /*!< 按键扫描固定节拍 (ms) */
#define KEY_DEBOUNCE_MS 20U /*!< 有效短按最小按住时长，用于滤除机械弹片抖动 (ms) */
#define KEY_LONG_PRESS_MS 1000U /*!< 长按事件触发阈值 (ms) */

typedef struct
{
    BspPinId_t pin; /*!< 绑定的板级逻辑引脚编号（物理极性已由 bsp_gpio 屏蔽） */
    uint16_t hold_ms; /*!< 当前连续按住的累计时长，用于消抖与短/长按判定 (ms) */
    KeyEvent_t event; /*!< 挂起待上层消费的按键事件（读后自动清零） */
} KeyObj_t;

/* 私有变量 */
static uint32_t key_last_scan_ms = 0U; /*!< 上次执行扫描的毫秒时间戳 (ms) */
static KeyObj_t key_objs[KEY_ID_COUNT] =
{
    [KEY_ID_1] = { .pin = BSP_PIN_KEY1 },
    [KEY_ID_2] = { .pin = BSP_PIN_KEY2 }
};

/* 对外函数 */

/**
  * @brief 初始化按键状态（上电若按键已处于按住状态，则屏蔽本次松手短按以防误启动）
  */
void Mod_Key_Init(void)
{
    key_last_scan_ms = Bsp_GetTickMs();

    for (uint32_t i = 0U; i < (uint32_t)KEY_ID_COUNT; i++)
    {
        bool pressed = Bsp_Gpio_ReadActive(key_objs[i].pin);

        /*
         * 上电防误触：若复位瞬间按键被按住或卡死，直接将 hold_ms 预置到 KEY_LONG_PRESS_MS，
         * 这样既不会在下一拍触发长按边沿，松手时也不会误判成一次短按而意外使能电机。
         */
        key_objs[i].hold_ms = pressed ? KEY_LONG_PRESS_MS : 0U;
        key_objs[i].event = KEY_EVENT_NONE;
    }
}

/**
  * @brief 按键周期轮询（内部自带 10 ms 门控，可在主循环无条件高频调用）
  */
void Mod_Key_Poll(void)
{
    uint32_t now_ms = Bsp_GetTickMs();

    /* 无符号减法天然兼容 32 位毫秒计数溢出回绕，未满 10 ms 直接返回 */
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

            /* 上限钳位在 60 s，防止长期按住导致 uint16_t 溢出回绕并重复触发长按 */
            if (k->hold_ms < 60000U)
            {
                k->hold_ms = (uint16_t)(k->hold_ms + KEY_SCAN_MS);
            }

            /* 仅在首次跨过长按阈值那一拍触发一次边沿事件，长按不连发 */
            if (prev_ms < KEY_LONG_PRESS_MS && k->hold_ms >= KEY_LONG_PRESS_MS)
            {
                k->event = KEY_EVENT_LONG_PRESS;
            }
        }
        else
        {
            /* 介于消抖时长与长按阈值之间松手，判定为一次有效短按；超时长按后松手不再重复发短按 */
            if (k->hold_ms >= KEY_DEBOUNCE_MS && k->hold_ms < KEY_LONG_PRESS_MS)
            {
                k->event = KEY_EVENT_CLICK;
            }

            k->hold_ms = 0U;
        }
    }
}

/**
  * @brief 读取并清除指定按键的挂起事件（消费一次即清零）
  * @param id 按键编号
  * @retval 按键事件类型；编号非法或无事件时返回 KEY_EVENT_NONE
  */
KeyEvent_t Mod_Key_GetEvent(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return KEY_EVENT_NONE;
    }

    KeyEvent_t ev = key_objs[id].event;

    /* 读后立即清零，保证每次短按或长按只会被业务层响应一次 */
    key_objs[id].event = KEY_EVENT_NONE;
    return ev;
}

/**
  * @brief 查询指定按键消抖后的当前按住状态（电平语义）
  * @param id 按键编号
  * @retval true 已持续按住超过消抖时间；false 松开、处于抖动期或编号非法
  */
bool Mod_Key_IsPressed(KeyId_t id)
{
    if (id >= KEY_ID_COUNT)
    {
        return false;
    }

    return (key_objs[id].hold_ms >= KEY_DEBOUNCE_MS);
}
