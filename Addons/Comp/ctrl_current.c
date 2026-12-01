/**
  ******************************************************************************
  * @file    ctrl_current.c
  * @brief   电流环交叉耦合解耦与反电动势前馈实现。
  * @note    使用滤波转速换算电角速度 ωe，并采用无噪声的参考电流 (id_ref, iq_ref)
  *          计算耦合项，避免 ADC 采样噪声跨轴放大。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "ctrl_current.h"
#include "motor_config.h"
#include "foc_math.h"
#include "obs_sensorless.h"
#include "sensorless_ctrl.h"

#if ENABLE_CURRENT_DECOUPLE

/* Private define ------------------------------------------------------------*/
#define RPM_TO_OMEGA_E ((FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS) /*!< 机械转速 (rpm) → 电角速度 (rad/s) */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  计算 20kHz 电流环 d/q 轴解耦与反电势前馈电压。
  * @param  m 电机结构体指针（只读）
  * @param  id_ref 已限幅的 d 轴电流给定 (A)
  * @param  iq_ref 已限幅的 q 轴电流给定 (A)
  * @param  ud_ff 输出：d 轴前馈电压 (V)
  * @param  uq_ff 输出：q 轴前馈电压 (V)
  * @retval None
  */
void CtrlCurrent_GetDecoupleFF(const Motor_t *m, float id_ref, float iq_ref, float *ud_ff, float *uq_ff)
{
    /* 仅在正常闭环运行态启用；校准态屏蔽，防止错误磁链初值干扰磁链辨识 */
    if (m->state != MOTOR_STATE_RUN || m->mode == CTRL_MODE_OPENLOOP)
    {
        *ud_ff = 0.0f;
        *uq_ff = 0.0f;
        return;
    }

    float omega_e;
    if (m->mode == CTRL_MODE_SENSORLESS)
    {
        /* I/F 强拖阶段屏蔽解耦前馈；切入无感闭环后直接用平滑观测电角速度 */
        if (!Sensorless_IsClosedLoop())
        {
            *ud_ff = 0.0f;
            *uq_ff = 0.0f;
            return;
        }
        /* 观测电角速度限幅到 1.3 倍最大转速：防 PLL 异常飞跑时前馈电压失控 */
        const float omega_limit = 1.3f * MOTOR_MAX_SPEED_RPM * RPM_TO_OMEGA_E;
        omega_e = FOC_Clamp(Obs_GetActive()->omega_e_int, -omega_limit, omega_limit);
    }
    else
    {
        /* 有感模式：滤波转速换算电角速度，避免差分测速噪声进入前馈 */
        omega_e = m->speed_rpm * RPM_TO_OMEGA_E;
    }

    /* d 轴前馈：抵消 q 轴电流产生的交叉耦合电压 -ωe·Lq·iq */
    *ud_ff = -omega_e * m->lq * iq_ref;

    /* q 轴前馈：抵消 d 轴耦合项 ωe·Ld·id，可选叠加反电动势 ωe·ψf */
#if ENABLE_BEMF_FF
    *uq_ff = omega_e * (m->ld * id_ref + m->flux_linkage);
#else
    *uq_ff = omega_e * m->ld * id_ref;
#endif
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：前馈电压恒为 0。
  */
void CtrlCurrent_GetDecoupleFF(const Motor_t *m, float id_ref, float iq_ref,
                               float *ud_ff, float *uq_ff)
{
    (void)m;
    (void)id_ref;
    (void)iq_ref;
    *ud_ff = 0.0f;
    *uq_ff = 0.0f;
}

#endif /* ENABLE_CURRENT_DECOUPLE */
