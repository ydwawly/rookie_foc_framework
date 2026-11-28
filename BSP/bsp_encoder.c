//
// Created by Administrator on 2026/11/28.
//

#include "bsp_encoder.h"
#include "main.h"
#include "spi.h"

// DMA 收发缓冲区必须为静态全局变量（禁止放在函数栈上）
static uint16_t spi_tx_dummy = 0x0000U;
static volatile uint16_t spi_rx_buf = 0U;

static volatile uint16_t enc_raw = 0U;
static volatile uint32_t enc_last_tick_ms = 0U;
static volatile bool     enc_valid = false;

void Bsp_Encoder_Init(void)
{
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
    enc_raw = 0U;
    enc_valid = false;
    enc_last_tick_ms = HAL_GetTick();
}

void Bsp_Encoder_TriggerRead(void)
{
    // 若 SPI 正忙，直接跳过，绝不阻塞 20kHz 中断
    if (HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY)
        return;

    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);

    // 16 位模式下 Size=1 表示收发 1 个 16-bit 字
    if (HAL_SPI_TransmitReceive_DMA(&hspi1,(uint8_t *)&spi_tx_dummy,(uint8_t *)&spi_rx_buf,1U) != HAL_OK)
    {
        HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
    }
}

void Bsp_Encoder_OnDmaComplete(void)
{
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
    enc_raw = spi_rx_buf;
    enc_last_tick_ms = HAL_GetTick();
    enc_valid = true;
}

void Bsp_Encoder_OnError(void)
{
    HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
}

uint16_t Bsp_Encoder_GetRaw(void)
{
    return enc_raw;
}

float Bsp_Encoder_GetAngleRad(void)
{
    return (float)enc_raw * ENCODER_RAD_PER_LSB;
}

uint32_t Bsp_Encoder_GetAgeMs(void)
{
    if (!enc_valid) return 0xFFFFFFFFU;
    return HAL_GetTick() - enc_last_tick_ms;
}
