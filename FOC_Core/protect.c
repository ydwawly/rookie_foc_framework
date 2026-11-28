//
// Created by Administrator on 2026/11/28.
//

#include "protect.h"
#include "motor.h"
#include "motor_config.h"
#include "bsp_encoder.h"
#include <math.h>

static uint8_t vbus_err_cnt = 0U;

void Protect_Reset(void)
{
    vbus_err_cnt = 0U;
}

bool Protect_CheckFast(Motor_t *m)
{
    if (fabsf(m->ia) > PROTECT_CURRENT_MAX_A || fabsf(m->ib) > PROTECT_CURRENT_MAX_A || fabsf(m->ic) > PROTECT_CURRENT_MAX_A)
    {
        m->fault_code |= FAULT_OVERCURRENT;
        return true;
    }
    return false;
}

bool Protect_CheckSlow(Motor_t *m)
{
    // 仅在功率级激活（运行/校准）时监控母线与编码器
    if (m->state != MOTOR_STATE_RUN && m->state != MOTOR_STATE_CALIB)
    {
        vbus_err_cnt = 0U;
        return false;
    }

    // 1. 母线过压 / 欠压（连续 3ms 超限才触发，防瞬态毛刺误报）
    if (m->vbus > PROTECT_VBUS_MAX_V || m->vbus < PROTECT_VBUS_MIN_V)
    {
        if (++vbus_err_cnt >= VBUS_DEBOUNCE_MS)
        {
            m->fault_code |= (m->vbus > PROTECT_VBUS_MAX_V) ? FAULT_OVERVOLT : FAULT_UNDERVOLT;
            return true;
        }
    }
    else
    {
        vbus_err_cnt = 0U;
    }

    // 2. 闭环模式下检查编码器是否失联（开环强拖模式不依赖编码器）
    if (m->state == MOTOR_STATE_RUN && m->mode != CTRL_MODE_OPENLOOP)
    {
        if (Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
        {
            m->fault_code |= FAULT_ENC_TIMEOUT;
            return true;
        }
    }

    return false;
}