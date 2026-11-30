/**
  ******************************************************************************
  * @file    bsp_encoder.h
  * @brief   磁编码器板级驱动对外接口（SPI1 寄存器直驱，16bit 单字收发）。
  *          非阻塞读取架构：
  *           + 20kHz ADC 中断末尾发起读取，SPI1 中断收尾并发布角度
  *           + 片选软件控制，NOP 延时保证建立/保持时序
  *           + 通信异常锁存故障，经数据年龄接口供失联保护判断
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H
#define ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/
#define ENCODER_RAD_PER_LSB (6.28318530718f / 65536.0f) /*!< 16bit 编码器每 LSB 对应的机械角度 (rad) */

/* Exported functions --------------------------------------------------------*/
/** @defgroup BSP_ENCODER_Exported_Functions 磁编码器驱动对外接口
  * @brief    函数详细说明见 bsp_encoder.c 定义处
  * @{
  */
void Bsp_Encoder_Init(void);
void Bsp_Encoder_TriggerRead(void);
void Bsp_Encoder_IRQHandler(void);
uint16_t Bsp_Encoder_GetRaw(void);
float Bsp_Encoder_GetAngleRad(void);
uint32_t Bsp_Encoder_GetAgeMs(void);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H */