/**
  * @file  bsp_encoder.h
  * @brief VCE2755Q 四线 SPI 磁编码器驱动（18-bit 角度 + CRC4 + 谐波线性化）
  */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

void Bsp_Encoder_Init(void);
void Bsp_Encoder_TriggerRead(void);
void Bsp_Encoder_IRQHandler(void);
float Bsp_Encoder_GetAngleRad(void);
bool Bsp_Encoder_IsOnline(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_ENCODER_H */
