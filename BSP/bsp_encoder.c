/**
  ******************************************************************************
  * @file    bsp_encoder.c
  * @brief   磁编码器板级驱动实现（SPI1 寄存器直驱，16bit 单字收发）。
  *          非阻塞读取流程：
  *           + TriggerRead：20kHz 中断末尾拉低片选、写 DR 启动硬件收发
  *           + IRQHandler：RXNE 中断读 DR、等 BSY 清零、释放片选并发布角度
  * @note    通信严重异常时锁存故障并关闭 SPI，不再自动重试，
  *          由 Motor 层编码器失联保护接管，需重新初始化或复位恢复。
  * @note    板级寄存器驱动黑盒：新手入门无需深究内部寄存器，直接调用对外 API 即可。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bsp_encoder.h"
#include "main.h"
#include "spi.h"

/* Private variables ---------------------------------------------------------*/
/* 最新编码器数据 */
static volatile uint16_t enc_raw = 0U; /*!< 最新原始角度码值 */
static volatile uint32_t enc_last_tick_ms = 0U; /*!< 最近一次成功接收的系统时刻 (ms) */

static volatile bool enc_valid = false; /*!< 已收到至少一帧有效数据 */
static volatile bool enc_busy = false; /*!< 一次 SPI 事务进行中 */
static volatile bool enc_fault = false; /*!< 通信故障锁存标志 */

/* 连续未完成次数及调试计数 */
static volatile uint32_t enc_missed = 0U; /*!< 上一帧未完成而跳过读取的累计次数 */
static volatile uint32_t enc_error_count = 0U; /*!< 通信故障累计次数 */

static uint8_t busy_ticks = 0U; /*!< 连续 busy 计数，达到阈值判定故障 */

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  片选时序保护延时（NOP 空转）。
  * @retval None
  * @note   170MHz 下 40 个 NOP 本身约 235ns，加上循环及总线开销实际延时更长，
  *         使用示波器最终确认片选时序
  */
static inline void Encoder_CsGuard(void)
{
    for (uint32_t i = 0U; i < 40U; ++i)
    {
        __NOP();
    }
}

/**
  * @brief  锁存通信故障：关闭 SPI 中断与外设，释放片选。
  * @retval None
  * @note   通信严重异常时调用，不再自动发起 SPI 请求，
  *         通过编码器失联保护通知 Motor 层，需重新初始化或复位后恢复
  */
static void Encoder_Fail(void)
{
    enc_fault = true;
    enc_valid = false;

    enc_error_count++;

    /* 关闭收发与错误中断 */
    CLEAR_BIT(SPI1->CR2, SPI_CR2_RXNEIE | SPI_CR2_ERRIE | SPI_CR2_TXEIE);

    NVIC_DisableIRQ(SPI1_IRQn);

    /* 关闭 SPI 外设并释放片选 */
    CLEAR_BIT(SPI1->CR1, SPI_CR1_SPE);

    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    enc_busy = false;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化编码器寄存器直驱：重配 SPI1 为中断式 16bit 收发。
  * @retval None
  * @note   CubeMX 已完成 Mode3、16bit、分频等基础配置，
  *         此处关闭 DMA 请求，改为 RXNE + ERR 中断驱动
  */
void Bsp_Encoder_Init(void)
{
    /* 片选默认拉高（未选中） */
    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    /* 复位全部状态变量 */
    enc_raw = 0U;
    enc_valid = false;
    enc_busy = false;
    enc_fault = false;

    enc_missed = 0U;
    enc_error_count = 0U;
    busy_ticks = 0U;

    enc_last_tick_ms = HAL_GetTick();

    /* 配置期间先屏蔽 SPI1 中断并关闭外设 */
    NVIC_DisableIRQ(SPI1_IRQn);

    __HAL_SPI_DISABLE(&hspi1);

    /* 禁用运行期 DMA 请求及发送中断 */
    CLEAR_BIT(SPI1->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_TXEIE | SPI_CR2_RXNEIE | SPI_CR2_ERRIE);

    /* 16bit 接收 FIFO 阈值 */
    CLEAR_BIT(SPI1->CR2, SPI_CR2_FRXTH);

    /* 清除初始化阶段可能残留的接收状态 */
    (void)SPI1->DR;
    (void)SPI1->SR;

    NVIC_ClearPendingIRQ(SPI1_IRQn);

    /* 开启接收完成及通信错误中断 */
    SET_BIT(SPI1->CR2, SPI_CR2_RXNEIE | SPI_CR2_ERRIE);

    __HAL_SPI_ENABLE(&hspi1);

    NVIC_EnableIRQ(SPI1_IRQn);
}

/**
  * @brief  非阻塞发起一次 16bit 角度读取。
  * @retval None
  * @note   由 20kHz ADC 中断调用；写 DR 后立即返回，
  *         接收由 SPI1 中断收尾，不占用快环时间
  */
void Bsp_Encoder_TriggerRead(void)
{
    if (enc_fault)
    {
        return;
    }

    /* 上一帧还未处理完成：累计跳过次数，连续 3 次判定故障 */
    if (enc_busy)
    {
        enc_missed++;

        if (++busy_ticks >= 3U)
        {
            Encoder_Fail();
        }

        return;
    }

    busy_ticks = 0U;

    uint32_t sr = SPI1->SR;

    /* 溢出/模式错误/帧格式错误：直接锁存故障 */
    if ((sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) != 0U)
    {
        Encoder_Fail();
        return;
    }

    /* 未满足正常发送条件（总线忙 / 发送缓冲非空 / 接收残留） */
    if ((sr & SPI_SR_BSY) != 0U ||
        (sr & SPI_SR_TXE) == 0U ||
        (sr & SPI_SR_RXNE) != 0U)
    {
        Encoder_Fail();
        return;
    }

    enc_busy = true;

    /* 拉低片选，保证片选建立时间 */
    ENC_CS_GPIO_Port->BRR = ENC_CS_Pin;

    __DSB();

    Encoder_CsGuard();

    /* 向 DR 写入 16bit，启动硬件 SPI 收发 */
    *(__IO uint16_t *)&SPI1->DR = 0x0000U;
}

/**
  * @brief  SPI1 RXNE / ERR 中断处理：收取角度帧并释放片选。
  * @retval None
  * @note   由 SPI1_IRQHandler 转发调用
  */
void Bsp_Encoder_IRQHandler(void)
{
    if (enc_fault)
    {
        return;
    }

    uint32_t sr = SPI1->SR;

    /* 溢出/模式错误/帧格式错误：直接锁存故障 */
    if ((sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) != 0U)
    {
        Encoder_Fail();
        return;
    }

    if ((sr & SPI_SR_RXNE) == 0U)
    {
        return;
    }

    /* 16bit 方式读取 DR */
    uint16_t rx = *(__IO uint16_t *)&SPI1->DR;

    if (!enc_busy)
    {
        Encoder_Fail();
        return;
    }

    /* 等待总线完成，必须有上限；禁止在 ISR 内使用依赖 SysTick 的超时等待 */
    uint32_t timeout = 128U;

    while ((SPI1->SR & SPI_SR_BSY) != 0U)
    {
        if (--timeout == 0U)
        {
            Encoder_Fail();
            return;
        }
    }

    /* 满足最后一个 SCK 边沿到 CS 上升沿的保持时间 */
    Encoder_CsGuard();

    ENC_CS_GPIO_Port->BSRR = ENC_CS_Pin;

    __DSB();

    /* 两次 SPI 事务之间的片选高电平时间 */
    Encoder_CsGuard();

    if (enc_fault)
    {
        return;
    }

    /* 发布最新接收的角度 */
    enc_raw = rx;
    enc_last_tick_ms = HAL_GetTick();
    enc_valid = true;

    enc_busy = false;
}

/**
  * @brief  获取原始角度码值。
  * @retval 16bit 编码器原始码值（0~65535）
  */
uint16_t Bsp_Encoder_GetRaw(void)
{
    return enc_raw;
}

/**
  * @brief  获取机械角度。
  * @retval 机械角度 (rad)，范围 [0, 2π)
  */
float Bsp_Encoder_GetAngleRad(void)
{
    return (float)enc_raw * ENCODER_RAD_PER_LSB;
}

/**
  * @brief  获取数据年龄，供编码器失联保护判断。
  * @retval 距最近一帧有效数据的时间 (ms)；故障或从未收到数据时返回 UINT32_MAX
  */
uint32_t Bsp_Encoder_GetAgeMs(void)
{
    if (enc_fault || !enc_valid)
    {
        return UINT32_MAX;
    }

    uint32_t last = enc_last_tick_ms;
    uint32_t now = HAL_GetTick();

    /* 无符号差值转有符号，天然处理 tick 溢出回绕 */
    int32_t diff = (int32_t)(now - last);

    return (diff >= 0) ? (uint32_t)diff : 0U;
}