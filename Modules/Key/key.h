/**
  * @file key.h
  */

#ifndef KEY_H
#define KEY_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>

    typedef enum
    {
        KEY_ID_1 = 0U, /*!< 板载按键 1 (KEY1) */
        KEY_ID_2, /*!< 板载按键 2 (KEY2) */
        KEY_ID_COUNT /*!< 按键总数 */
    } KeyId_t;

    typedef enum
    {
        KEY_EVENT_NONE = 0U, /*!< 无事件 */
        KEY_EVENT_CLICK, /*!< 短按（松手触发） */
        KEY_EVENT_LONG_PRESS /*!< 长按（按住到达 1000 ms 立刻触发一次） */
    } KeyEvent_t;

    void Mod_Key_Init(void);
    void Mod_Key_Poll(void);
    KeyEvent_t Mod_Key_GetEvent(KeyId_t id);
    bool Mod_Key_IsPressed(KeyId_t id);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* KEY_H */