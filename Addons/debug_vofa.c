/**
  ******************************************************************************
  * @file    debug_vofa.c
  * @brief   VOFA+ 上位机波形调试实现（USART3 DMA + JustFloat 协议）。
  * @note    非阻塞发送：串口忙则直接跳过本帧，不影响控制节拍。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "debug_vofa.h"
#include "motor_config.h"
#include "usart.h"

#if ENABLE_DEBUG_VOFA

/* Private define ------------------------------------------------------------*/
#define VOFA_CH_COUNT 8U /*!< 波形通道数 */

/* Private typedef -----------------------------------------------------------*/
/**
  * @brief JustFloat 帧格式：8 路 float + 固定帧尾 0x00 0x00 0x80 0x7F
  */
typedef struct __attribute__((packed))
{
    float ch[VOFA_CH_COUNT]; /*!< 通道数据 */
    uint8_t tail[4]; /*!< JustFloat 协议帧尾 */
} VofaFrame_t;

/* Private variables ---------------------------------------------------------*/
/* 静态缓冲区供 DMA 后台发送，禁止放在局部栈上 */
static VofaFrame_t vofa_tx = {
    .tail = { 0x00U, 0x00U, 0x80U, 0x7FU }
};

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  通过 USART3 DMA 发送一帧 VOFA+ JustFloat 波形数据（非阻塞，忙则跳过）。
  * @param  m 电机结构体指针（只读）
  * @retval None
  * @note   通道顺序：[0]vel_ref [1]speed_rpm [2]target_iq [3]iq
  *                  [4]id [5]target_pos [6]total_pos [7]vbus
  */
void Debug_Vofa_Send(const Motor_t *m)
{
    /* 串口忙则跳过本帧 */
    if (huart3.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    /* 填充 8 通道波形数据 */
    vofa_tx.ch[0] = m->vel_ref;
    vofa_tx.ch[1] = m->speed_rpm;
    vofa_tx.ch[2] = m->target_iq;
    vofa_tx.ch[3] = m->iq;
    vofa_tx.ch[4] = m->id;
    vofa_tx.ch[5] = m->target_pos;
    vofa_tx.ch[6] = m->total_pos;
    vofa_tx.ch[7] = m->vbus;

    HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&vofa_tx, sizeof(vofa_tx));
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：波形发送为空操作。
  */
void Debug_Vofa_Send(const Motor_t *m)
{
    (void)m;
}

#endif /* ENABLE_DEBUG_VOFA */