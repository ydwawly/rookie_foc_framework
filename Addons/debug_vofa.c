#include "debug_vofa.h"
#include "motor_config.h"
#include "usart.h"

#if ENABLE_DEBUG_VOFA

#define VOFA_CH_COUNT  8U

typedef struct __attribute__((packed)) {
    float   ch[VOFA_CH_COUNT];
    uint8_t tail[4];
} VofaFrame_t;

// 静态缓冲区供 DMA 后台发送，禁止放在局部栈上
static VofaFrame_t vofa_tx = {
    .tail = { 0x00U, 0x00U, 0x80U, 0x7FU }
};

void Debug_Vofa_Send(const Motor_t *m)
{
    if (huart3.gState != HAL_UART_STATE_READY)
        return;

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

void Debug_Vofa_Send(const Motor_t *m)
{
    (void)m;
}

#endif