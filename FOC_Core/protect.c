/**
  ******************************************************************************
  * @file    protect.c
  * @brief   电机保护模块实现。
  *          快环检查三相瞬时过流；慢环检查母线电压（3ms 去抖）与编码器
  *          失联，仅在功率级激活（运行/校准）时监控。
  * @note    触发故障时置位 m->fault_code 并返回 true，
  *          由调用方（Motor 模块）执行紧急停机。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "protect.h"
#include "motor.h"
#include "motor_config.h"
#include "bsp_encoder.h"
#include <math.h>

/* Private variables ---------------------------------------------------------*/
static uint8_t vbus_err_cnt = 0U; /*!< 母线电压异常连续计数 (ms)，用于去抖 */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  清除内部去抖计数器（在解除故障或重启时调用）。
  * @retval None
  */
void Protect_Reset(void)
{
    vbus_err_cnt = 0U;
}

/**
  * @brief  20kHz 快环保护：检查三相瞬时过流。
  * @param  m 电机结构体指针
  * @retval true  触发过流故障（已置位 FAULT_OVERCURRENT）
  * @retval false 电流正常
  */
bool Protect_CheckFast(Motor_t *m)
{
    /* 任一相电流瞬时值超限即触发，立即关断不做去抖 */
    if (fabsf(m->ia) > PROTECT_CURRENT_MAX_A || fabsf(m->ib) > PROTECT_CURRENT_MAX_A || fabsf(m->ic) > PROTECT_CURRENT_MAX_A)
    {
        m->fault_code |= FAULT_OVERCURRENT;
        return true;
    }

    return false;
}

/**
  * @brief  1kHz 慢环保护：检查母线过压/欠压（3ms 去抖）及编码器超时。
  * @param  m 电机结构体指针
  * @retval true  触发故障（已置位对应故障标志）
  * @retval false 状态正常
  */
bool Protect_CheckSlow(Motor_t *m)
{
    /* 仅在功率级激活（运行/校准）时监控母线与编码器 */
    if (m->state != MOTOR_STATE_RUN && m->state != MOTOR_STATE_CALIB)
    {
        vbus_err_cnt = 0U;
        return false;
    }

    /* 1. 母线过压 / 欠压（连续 3ms 超限才触发，防瞬态毛刺误报） */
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

    /* 2. 编码器失联检查：闭环运行与辨识/校准均依赖编码器反馈，开环强拖不依赖 */
    bool encoder_required = (m->state == MOTOR_STATE_CALIB) || (m->state == MOTOR_STATE_RUN &&
                            m->mode != CTRL_MODE_OPENLOOP && m->mode != CTRL_MODE_SENSORLESS);

    if (encoder_required)
    {
        if (Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
        {
            m->fault_code |= FAULT_ENC_TIMEOUT;
            return true;
        }
    }

    return false;
}