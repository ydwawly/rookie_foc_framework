/**
  * @file  bsp_sys.h
  * @brief 板级底座统一初始化、毫秒时基与安全停机封装
  */

#ifndef BSP_SYS_H
#define BSP_SYS_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

bool Bsp_Init(void);
uint32_t Bsp_GetTickMs(void);
void Bsp_DelayMs(uint32_t delay_ms);
void Bsp_Panic(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_SYS_H */
