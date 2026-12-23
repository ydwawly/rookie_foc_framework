/**
  * @file bsp_encoder.c
  * @brief VCE2755Q 四线 SPI 磁编码器驱动实现（18-bit 绝对角度 + CRC4 校验 + 1+2+8 阶静态线性化）
  * @note 采样时序：
  *       1. TIM8_CH4 在 PWM 上计数波峰前约 8.5 µs 触发 Bsp_Encoder_TriggerRead() 启动 4 字节 SPI 读取；
  *       2. 约 6.5 µs 后 SPI1_IRQHandler 收齐 4 字节并完成 CRC4 与磁状态校验，更新 enc_raw18；
  *       3. 紧随其后的 PWM 波峰 ADC 中断直接读到刚锁存的新鲜角度，将角度采样延时压到最低。
  */

/* Includes */
#include "bsp_encoder.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "main.h"
#include "spi.h"

/* 私有宏定义 */
#define VCE_CMD_READ_ANGLE 0x83U /*!< VCE2755Q 连续读 reg0x03~0x05 角度命令字节 */
#define VCE_TWO_PI 6.28318530718f /*!< 单圈弧度 2π (rad) */
#define VCE_RAD_PER_LSB (VCE_TWO_PI / 262144.0f) /*!< 18-bit（262144 线）每 LSB 弧度 (rad/LSB) */
#define VCE_FRAME_BYTES 4U /*!< 单次 SPI 事务字节数：命令回显 + reg0x03/04/05 */
#define VCE_STAT_ERR_MASK 0x30U /*!< reg0x05 中弱磁/过磁与内部异常状态位掩码 (SMF/BTE) */
#define VCE_CRC4_MASK 0x0FU /*!< reg0x05 低 4 位 CRC4 校验码掩码 */
#define VCE_CS_GUARD_NOPS 20U /*!< 片选建立/保持延时空转次数（170 MHz 下约 250 ns） */
#define VCE_BSY_TIMEOUT 128U /*!< 释放片选前等待 SPI 末字节移位完成的轮询上限 */

/* 私有变量 */

/* CRC4 半字节查表：多项式 x^4 + x + 1 (0x3)，初值 0，MSB 先入 */
static const uint8_t crc4_lut[16] =
{
    0U, 3U, 6U, 5U, 12U, 15U, 10U, 9U,
    11U, 8U, 13U, 14U, 7U, 4U, 1U, 2U
};

static volatile uint32_t enc_raw18 = 0U; /*!< 最新通过校验的 18-bit 原始角度码值 [0, 262143] */
static volatile uint32_t enc_last_ms = 0U; /*!< 最近一次收到有效角度帧的系统时间戳 (ms) */
static volatile bool enc_valid = false; /*!< 上电以来是否已收到至少一帧有效角度 */
static volatile bool enc_busy = false; /*!< 单帧 4 字节 SPI 事务进行中标志 */

static uint8_t rx_buf[VCE_FRAME_BYTES]; /*!< 当前 SPI 帧的 4 字节接收缓冲 */
static uint8_t rx_idx = 0U; /*!< 当前帧已接收字节计数 [0, 4] */

/* 私有函数声明 */
static inline void ENC_CsGuard(void);
static inline uint8_t ENC_CalcCrc4(uint32_t data20);
static void ENC_ResetBus(void);
static inline float ENC_LinearizeAngle(float raw_angle_rad);

/* 对外函数 */

/**
  * @brief 初始化 SPI1 为 VCE2755Q 专用时序并开启字节接收/错误中断
  * @note 直接按寄存器配置为 8-bit 帧、5.3125 MHz（PCLK2 / 32）、SPI Mode 3 (CPOL=1, CPHA=1)，
  *       绕过 HAL 冗长状态机以把 20 kHz 编码器中断耗时压缩到微秒级。
  */
void Bsp_Encoder_Init(void)
{
    /* 默认拉高片选释放芯片，清空软件状态 */
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    enc_raw18 = 0U;
    enc_valid = false;
    enc_busy = false;
    rx_idx = 0U;
    enc_last_ms = HAL_GetTick();

    NVIC_DisableIRQ(SPI1_IRQn);
    __HAL_SPI_DISABLE(&hspi1);

    /* 配置 8-bit / Mode 3 / 5.3125 MHz，并置 FRXTH=1 使 RXNE 按 1 字节触发 */
    MODIFY_REG(SPI1->CR1, SPI_CR1_BR | SPI_CR1_CPOL | SPI_CR1_CPHA,
               SPI_BAUDRATEPRESCALER_32 | SPI_POLARITY_HIGH | SPI_PHASE_2EDGE);
    CLEAR_BIT(SPI1->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN |
              SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
    MODIFY_REG(SPI1->CR2, SPI_CR2_DS, SPI_DATASIZE_8BIT);
    SET_BIT(SPI1->CR2, SPI_CR2_FRXTH);

    /* 重新使能 SPI，排空残留 FIFO 后开启 RXNE 与错误中断 */
    __HAL_SPI_ENABLE(&hspi1);
    ENC_ResetBus();
    NVIC_ClearPendingIRQ(SPI1_IRQn);

    SET_BIT(SPI1->CR2, SPI_CR2_RXNEIE | SPI_CR2_ERRIE);
    NVIC_EnableIRQ(SPI1_IRQn);
}

/**
  * @brief 预触发一次编码器 4 字节 SPI 读角度事务
  * @note 由 TIM8_CH4 比较中断在 PWM 波峰前调用；若检测到上一帧未收完或总线异常，立即复位总线并放弃本拍
  */
void Bsp_Encoder_TriggerRead(void)
{
    uint32_t sr = SPI1->SR;

    /* 总线忙、存在溢出/模式错误或 FIFO 非空时自恢复，绝不把残帧拼进下一帧 */
    if (enc_busy ||
        (sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE | SPI_SR_BSY | SPI_SR_RXNE)) != 0U ||
        (sr & SPI_SR_TXE) == 0U)
    {
        ENC_ResetBus();
        return;
    }

    enc_busy = true;
    rx_idx = 0U;

    /* 拉低片选并等待片选建立时间 (>= 100 ns) 再发时钟 */
    ENC_CS_GPIO_Port->BRR = ENC_CS_Pin;
    __DSB();
    ENC_CsGuard();

    /* 利用 STM32G4 32-bit TX FIFO 一次压入全部 4 字节（命令 0x83 + 3 字节哑元时钟），零 CPU 轮询等待 */
    *(__IO uint8_t *)&SPI1->DR = VCE_CMD_READ_ANGLE;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
    *(__IO uint8_t *)&SPI1->DR = 0x00U;
}

/**
  * @brief SPI1 收包与错误处理中断：攒满 4 字节后校验磁场状态位与 CRC4，通过后更新角度
  * @note 由 SPI1_IRQHandler 直接调用；校验失败的脏帧会被静默丢弃（沿用上一拍有效角），避免换相跳变
  */
void Bsp_Encoder_IRQHandler(void)
{
    /* 1. 总线溢出/帧错误时立即复位释放片选 */
    if ((SPI1->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) != 0U)
    {
        ENC_ResetBus();
        return;
    }

    /* 2. 排空当前已到达的 RX FIFO 字节 */
    while ((SPI1->SR & SPI_SR_RXNE) != 0U)
    {
        uint8_t rx_byte = *(__IO uint8_t *)&SPI1->DR;

        if (enc_busy && rx_idx < VCE_FRAME_BYTES)
        {
            rx_buf[rx_idx++] = rx_byte;
        }
    }

    /* 未收满 4 字节则退出，等待后续字节中断 */
    if (!enc_busy || rx_idx < VCE_FRAME_BYTES)
    {
        return;
    }

    /* 3. 等待末字节物理移位完成并满足片选保持时间 (>= 94 ns) 后再拉高 CSN */
    uint32_t timeout_cnt = VCE_BSY_TIMEOUT;

    while (((SPI1->SR & SPI_SR_BSY) != 0U) && (--timeout_cnt > 0U))
    {
    }

    ENC_CsGuard();
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;
    __DSB();
    enc_busy = false;

    /*
     * 4. 解包 VCE2755Q 响应帧（rx_buf[0] 为命令回显，rx_buf[1..3] 为 reg0x03/04/05）：
     *    - 高 18 bit：绝对角度码值；
     *    - 中间 2 bit（reg_c[5:4]）：磁场强度/内部错误标志 SMF/BTE（全 0 表示正常）；
     *    - 低 4 bit（reg_c[3:0]）：高 20 bit 有效载荷的 CRC4 校验值。
     */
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
  * @brief 读取单圈机械角（含可选的 1+2+8 阶静态谐波线性化，尚未乘以编码器方向符号）
  * @retval 单圈机械角 [0, 2π) (rad)
  */
float Bsp_Encoder_GetAngleRad(void)
{
    float raw_angle_rad = (float)enc_raw18 * VCE_RAD_PER_LSB;

    return ENC_LinearizeAngle(raw_angle_rad);
}

/**
  * @brief 判断编码器通信是否在线（最近有效帧距今未超时）
  * @param timeout_ms 允许的最大无有效帧间隔 (ms)
  * @retval true 编码器在线且校验正常；false 上电尚未收到有效帧或通信已超时
  */
bool Bsp_Encoder_IsOnline(uint32_t timeout_ms)
{
    if (!enc_valid)
    {
        return false;
    }

    uint32_t last_ms = enc_last_ms;
    uint32_t now_ms = HAL_GetTick();

    /* 有符号差值比较可防止 32 位毫秒计时器回绕时误判超时 */
    return ((int32_t)(now_ms - last_ms) <= (int32_t)timeout_ms);
}

/* 私有函数实现 */

/* 片选建立/保持时间守护：约 250 ns，满足 VCE2755Q 建立 (>= 100 ns) 与保持 (>= 94 ns) 时序要求 */
static inline void ENC_CsGuard(void)
{
    for (uint32_t i = 0U; i < VCE_CS_GUARD_NOPS; ++i)
    {
        __NOP();
    }
}

/* 按半字节查表计算 20-bit 载荷（5 个半字节，MSB 先入）的 CRC4 校验值 */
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

/* SPI 单帧异常自恢复：释放片选、排空 RX FIFO 并读 SR 清除 OVR 标志，防止外设锁死 */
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

/*
 * 编码器 1+2+8 阶静态谐波线性化：
 * - 在物理编码器坐标系下直接扣除磁铁安装偏心（1 阶）、磁铁倾角/椭圆度（2 阶）与芯片固有谐波（8 阶）；
 * - 只需调用 1 次硬件 CORDIC 求 (sin θ, cos θ)，再利用倍角公式递推 2θ -> 4θ -> 8θ，零额外三角耗时；
 * - 输出重新折叠回 [0, 2π)，使上层 FOC 与辨识模块透明受益。
 */
static inline float ENC_LinearizeAngle(float raw_angle_rad)
{
#if BSP_ENC_LINEARIZE_EN
    float s1 = 0.0f;
    float c1 = 0.0f;

    FOC_Port_SinCosWrapped(raw_angle_rad, &s1, &c1);

    /* 倍角公式递推：cos(2x) = cos^2(x) - sin^2(x)，sin(2x) = 2·sin(x)·cos(x) */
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
