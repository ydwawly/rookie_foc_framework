/**
  * @file  bsp_encoder.c
  * @brief VCE2755Q 四线 SPI 磁编码器驱动实现（18-bit 角度 + CRC4 + 1+2+8 阶线性化）
  */

/* Includes */
#include "bsp_encoder.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "main.h"
#include "spi.h"

/* 私有宏定义 */
#define VCE_CMD_READ_ANGLE 0x83U /*!< VCE2755Q 读角度命令字节 */
#define VCE_TWO_PI 6.28318530718f /*!< 单圈弧度 2π (rad) */
#define VCE_RAD_PER_LSB (VCE_TWO_PI / 262144.0f) /*!< 18-bit 编码器每 LSB 弧度 (rad/LSB) */
#define VCE_FRAME_BYTES 4U /*!< 单次 SPI 事务字节数：命令回显 + reg0x03/04/05 */
#define VCE_STAT_ERR_MASK 0x30U /*!< 弱磁与内部异常状态位掩码 (SMF/BTE) */
#define VCE_CRC4_MASK 0x0FU /*!< 末字节低 4 位 CRC4 掩码 */
#define VCE_CS_GUARD_NOPS 20U /*!< 片选建立/保持延时空转次数（170 MHz 下约 250 ns） */
#define VCE_BSY_TIMEOUT 128U /*!< 末字节移位完成轮询上限 */

/* 私有变量 */

/* CRC4 半字节查表：多项式 x^4 + x + 1 (0x3)，初值 0，MSB 先发 */
static const uint8_t crc4_lut[16] =
{
    0U, 3U, 6U, 5U, 12U, 15U, 10U, 9U,
    11U, 8U, 13U, 14U, 7U, 4U, 1U, 2U
};

static volatile uint32_t enc_raw18 = 0U; /*!< 最新有效 18-bit 原始角度码值 */
static volatile uint32_t enc_last_ms = 0U; /*!< 最近一次有效收包时间戳 (ms) */
static volatile bool enc_valid = false; /*!< 已收到至少一帧有效角度标志 */
static volatile bool enc_busy = false; /*!< 单帧 SPI 事务进行中标志 */

static uint8_t rx_buf[VCE_FRAME_BYTES]; /*!< 单帧接收缓冲 */
static uint8_t rx_idx = 0U; /*!< 当前帧已收字节计数 */

/* 私有函数声明 */
static inline void ENC_CsGuard(void);
static inline uint8_t ENC_CalcCrc4(uint32_t data20);
static void ENC_ResetBus(void);
static inline float ENC_LinearizeAngle(float raw_angle_rad);

/* 对外函数 */

/**
  * @brief 初始化 SPI1 为 VCE2755Q 专用时序并开启中断收包
  * @note  寄存器配置为 8-bit 帧、5.3125 MHz (/32)、SPI Mode 3 (CPOL=1, CPHA=1)
  */
void Bsp_Encoder_Init(void)
{
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    enc_raw18 = 0U;
    enc_valid = false;
    enc_busy = false;
    rx_idx = 0U;
    enc_last_ms = HAL_GetTick();

    NVIC_DisableIRQ(SPI1_IRQn);
    __HAL_SPI_DISABLE(&hspi1);

    /* 配置 8-bit / Mode 3 / 5.3125 MHz 并设 RXNE 阈值为 1 字节 */
    MODIFY_REG(SPI1->CR1, SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA,
               SPI_BAUDRATEPRESCALER_32 | SPI_POLARITY_HIGH | SPI_PHASE_2EDGE);
    CLEAR_BIT(SPI1->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN |
              SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
    MODIFY_REG(SPI1->CR2, SPI_CR2_DS, SPI_DATASIZE_8BIT);
    SET_BIT(SPI1->CR2, SPI_CR2_FRXTH);

    __HAL_SPI_ENABLE(&hspi1);
    ENC_ResetBus();
    NVIC_ClearPendingIRQ(SPI1_IRQn);

    SET_BIT(SPI1->CR2, SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
    NVIC_EnableIRQ(SPI1_IRQn);
}

/**
  * @brief 预触发一次编码器 4 字节 SPI 读角度事务
  * @note  由 TIM8_CH4 比较中断在 PWM 波峰前调用；总线忙或异常时自恢复并放弃本拍
  */
void Bsp_Encoder_TriggerRead(void)
{
    uint32_t sr = SPI1->SR;

    if (enc_busy ||
        (sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE | SPI_SR_BSY | SPI_SR_RXNE)) != 0U ||
        (sr & SPI_SR_TXE) == 0U)
    {
        ENC_ResetBus();
        return;
    }

    enc_busy = true;
    rx_idx = 0U;

    ENC_CS_GPIO_Port->BRR = ENC_CS_Pin;
    __DSB();
    ENC_CsGuard();

    /* 一次压入 4 字节至 TX FIFO：读命令 0x83 + 3 字节哑元时钟 */
    *(__IO uint8_t *)&SPI1->DR = VCE_CMD_READ_ANGLE;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
}

/**
  * @brief SPI1 收包与错误处理中断：攒满 4 字节后校验状态位与 CRC4 并更新角度
  * @note  由 SPI1_IRQHandler 直接调用，校验失败帧静默丢弃
  */
void Bsp_Encoder_IRQHandler(void)
{
    if ((SPI1->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) != 0U)
    {
        ENC_ResetBus();
        return;
    }

    while ((SPI1->SR & SPI_SR_RXNE) != 0U)
    {
        uint8_t rx_byte = *(__IO uint8_t *)&SPI1->DR;

        if (enc_busy && rx_idx < VCE_FRAME_BYTES)
        {
            rx_buf[rx_idx++] = rx_byte;
        }
    }

    if (!enc_busy || rx_idx < VCE_FRAME_BYTES)
    {
        return;
    }

    /* 等待末字节移位完成并满足片选保持时间后再释放 CSN */
    uint32_t timeout_cnt = VCE_BSY_TIMEOUT;

    while (((SPI1->SR & SPI_SR_BSY) != 0U) && (--timeout_cnt > 0U))
    {
    }

    ENC_CsGuard();
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;
    __DSB();
    enc_busy = false;

    /* 解包 reg0x03/04/05 的 20-bit 有效载荷并校验弱磁/溢出标志与 CRC4 */
    uint8_t reg_a = rx_buf[1];
    uint8_t reg_b = rx_buf[2];
    uint8_t reg_c = rx_buf[3];
    uint32_t data20 = ((uint32_t)reg_a << 12U) | ((uint32_t)reg_b << 4U) | ((uint32_t)reg_c >> 4U);

    if (((reg_c & VCE_STAT_ERR_MASK) == 0U) && (ENC_CalcCrc4(data20) == (reg_c & VCE_CRC4_MASK)))
    {
        enc_raw18 = ((uint32_t)reg_a << 10U) | ((uint32_t)reg_b << 2U) | ((uint32_t)reg_c >> 6U);
        enc_last_ms = HAL_GetTick();
        enc_valid = true;
    }
}

/**
  * @brief  读取单圈机械角（含可选的 1+2+8 阶静态谐波线性化，未乘编码器方向符号）
  * @retval 单圈机械角 [0, 2π) (rad)
  */
float Bsp_Encoder_GetAngleRad(void)
{
    float raw_angle_rad = (float)enc_raw18 * VCE_RAD_PER_LSB;

    return ENC_LinearizeAngle(raw_angle_rad);
}

/**
  * @brief  判断编码器是否在线（最近有效帧距今未超时）
  * @param  timeout_ms 允许的最大无有效帧间隔 (ms)
  * @retval true 编码器在线；false 未收到有效帧或已超时
  */
bool Bsp_Encoder_IsOnline(uint32_t timeout_ms)
{
    if (!enc_valid)
    {
        return false;
    }

    uint32_t last_ms = enc_last_ms;
    uint32_t now_ms = HAL_GetTick();

    return ((int32_t)(now_ms - last_ms) <= (int32_t)timeout_ms);
}

/* 私有函数实现 */

/* 片选建立/保持时间守护：约 250 ns，满足 VCE2755Q 建立 (>=100 ns) 与保持 (>=94 ns) 要求 */
static inline void ENC_CsGuard(void)
{
    for (uint32_t i = 0U; i < VCE_CS_GUARD_NOPS; ++i)
    {
        __NOP();
    }
}

/* 计算 20-bit 载荷的 CRC4 校验值（半字节查表，MSB 先入） */
static inline uint8_t ENC_CalcCrc4(uint32_t data20)
{
    uint8_t crc = 0U;

    crc = crc4_lut[crc ^ ((data20 >> 16U) & 0x0FU)];
    crc = crc4_lut[crc ^ ((data20 >> 12U) & 0x0FU)];
    crc = crc4_lut[crc ^ ((data20 >> 8U) & 0x0FU)];
    crc = crc4_lut[crc ^ ((data20 >> 4U) & 0x0FU)];
    crc = crc4_lut[crc ^ (data20 & 0x0FU)];
    return crc;
}

/* SPI 单帧异常自恢复：释放片选并排空 RX FIFO，避免外设锁死 */
static void ENC_ResetBus(void)
{
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    while ((SPI1->SR & SPI_SR_RXNE) != 0U)
    {
        (void)*(__IO uint8_t *)&SPI1->DR;
    }

    (void)SPI1->SR;
    rx_idx = 0U;
    enc_busy = false;
}

/* 编码器 1+2+8 阶静态谐波线性化：扣除安装偏心与芯片固有角误差（输入输出均为 [0, 2π)） */
static inline float ENC_LinearizeAngle(float raw_angle_rad)
{
#if BSP_ENC_LINEARIZE_EN
    float s1 = 0.0f;
    float c1 = 0.0f;

    FOC_Port_SinCosWrapped(raw_angle_rad, &s1, &c1);

    /* 倍角公式递推 2 -> 4 -> 8 阶谐波，免重复三角运算 */
    float c2 = c1 * c1 - s1 * s1;
    float s2 = 2.0f * s1 * c1;
    float c4 = c2 * c2 - s2 * s2;
    float s4 = 2.0f * s2 * c2;
    float c8 = c4 * c4 - s4 * s4;
    float s8 = 2.0f * s4 * c4;

    float err_rad = (BSP_ENC_H1_COS_RAD * c1 + BSP_ENC_H1_SIN_RAD * s1) +
                    (BSP_ENC_H2_COS_RAD * c2 + BSP_ENC_H2_SIN_RAD * s2) +
                    (BSP_ENC_H8_COS_RAD * c8 + BSP_ENC_H8_SIN_RAD * s8);

    float angle_rad = raw_angle_rad - err_rad;

    if (angle_rad < 0.0f)
    {
        angle_rad += VCE_TWO_PI;
    }
    else if (angle_rad >= VCE_TWO_PI)
    {
        angle_rad -= VCE_TWO_PI;
    }

    return angle_rad;
#else
    return raw_angle_rad;
#endif /* BSP_ENC_LINEARIZE_EN */
}
