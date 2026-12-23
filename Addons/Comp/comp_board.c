/**
  * @file comp_board.c
  * @brief 本板专属速度环调优（36 阶测速净化 / 低速增益调度 / 齿槽与摩擦前馈）
  * @note 标定数据仅对应 JF-探索者 V1.1 + TYI-4008 + VCE2755Q，更换硬件时请关闭对应开关
  */

/* Includes */
#include "comp_board.h"
#include "comp_config.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#if COMP_COGGING_FF_EN
#include "cogging_table.h"
#endif /* COMP_COGGING_FF_EN */

/* 私有状态与常量 */
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
static bool spd_inited = false; /*!< 净化测速历史已初始化标志 */
static float prev_spd_angle = 0.0f; /*!< 上一拍净化测速机械角 (rad) */
static float spd_lpf_rpm = 0.0f; /*!< 净化并滤波后的转速 (rpm) */
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */

#if COMP_COGGING_FF_EN
#define COGGING_LO_SIZE 256U /*!< 低频齿槽表长（2 的幂） */
#define COGGING_HI_SIZE 1024U /*!< 高频齿槽表长（2 的幂） */

static float Cogging_Lookup(const float *lut, uint32_t size, float angle_rad);
#endif /* COMP_COGGING_FF_EN */

/* 对外函数 */

/**
  * @brief 复位板级速度调优历史状态
  */
void CompBoard_Reset(void)
{
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
    spd_inited = false;
    prev_spd_angle = 0.0f;
    spd_lpf_rpm = 0.0f;
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */
}

/**
  * @brief 1 kHz 速度环输入：低速增益调度与 VCE2755Q 36 阶测速净化
  * @param m 电机句柄
  * @note 启用后会用净化并低通滤波后的转速覆盖 motor.c 的基础差分 m->speed_rpm
  */
void CompBoard_SpeedIn(Motor_t *m)
{
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
    /* 1. 确定本拍参考转速（力矩模式优先用已净化转速，避免被未净化差分干扰） */
    float ref_rpm = 0.0f;
    if (m->state == MOTOR_STATE_RUN)
    {
        if (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION)
        {
            ref_rpm = m->speed_ref;
        }
        else if (m->mode == CTRL_MODE_TORQUE && spd_inited)
        {
            ref_rpm = spd_lpf_rpm;
        }
        else
        {
            ref_rpm = m->speed_rpm;
        }
    }

    float abs_rpm = fabsf(ref_rpm);
    float tau_lpf_s = SPEED_LPF_TAU_S;

    /* 2. 低速高刚度 -> 中高速平滑退回调度 */
#if COMP_SPEED_SCHED_EN
    float ratio = Comp_FadeWeight(abs_rpm, COMP_SPEED_SCHED_LO_RPM, COMP_SPEED_SCHED_HI_RPM);
    tau_lpf_s = COMP_SPEED_LOW_TAU_S + ratio * (SPEED_LPF_TAU_S - COMP_SPEED_LOW_TAU_S);

    if (m->state == MOTOR_STATE_RUN &&
        (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION))
    {
        m->pid_speed.kp = COMP_SPEED_LOW_KP + ratio * (SPEED_LOOP_KP - COMP_SPEED_LOW_KP);
        m->pid_speed.ki = COMP_SPEED_LOW_KI + ratio * (SPEED_LOOP_KI - COMP_SPEED_LOW_KI);
    }
#endif /* COMP_SPEED_SCHED_EN */

    /* 3. 扣除编码器 36 阶随速角误差（仅用于测速，不影响换相与累计位置） */
    float spd_angle = m->mech_angle;
#if COMP_SPEED_H36_EN
    float gain_h36 = Comp_FadeWeight(abs_rpm, COMP_H36_FADE_LO_RPM, COMP_H36_FADE_HI_RPM);
    if (gain_h36 > 0.0f)
    {
        float amp_rad = COMP_H36_AMP0_RAD + COMP_H36_AMP_K_RAD_RPM * abs_rpm;
        float wm = ref_rpm * (FOC_TWO_PI / 60.0f);
        float arg = 36.0f * (m->mech_angle + wm * COMP_H36_LEAD_S) + COMP_H36_PHASE_RAD;
        float s36 = 0.0f;
        float c36 = 0.0f;

        FOC_SinCos(arg, &s36, &c36);
        spd_angle = FOC_WrapAngle(m->mech_angle - gain_h36 * amp_rad * c36);
    }
#endif /* COMP_SPEED_H36_EN */

    /* 4. 差分测速 + 一阶低通滤波（覆盖 motor.c 的基础差分转速） */
    if (!spd_inited)
    {
        prev_spd_angle = spd_angle;
        spd_lpf_rpm = m->speed_rpm;
        spd_inited = true;
    }
    else
    {
        float d_angle = FOC_WrapPi(spd_angle - prev_spd_angle);
        float raw_rpm = (d_angle / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (tau_lpf_s + SLOW_LOOP_DT);

        prev_spd_angle = spd_angle;
        spd_lpf_rpm += alpha * (raw_rpm - spd_lpf_rpm);
        m->speed_rpm = spd_lpf_rpm;
    }
#else
    (void)m;
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */
}

/**
  * @brief 1 kHz 速度环输出前馈：库仑摩擦 + 双频段齿槽转矩 LUT
  * @param m 电机句柄
  */
void CompBoard_SpeedFF(Motor_t *m)
{
#if COMP_COGGING_FF_EN
    if (m->mode != CTRL_MODE_SPEED && m->mode != CTRL_MODE_POSITION)
    {
        return;
    }

    float abs_rpm = fabsf(m->speed_ref);
    float iq_fric = 0.0f;
    if (abs_rpm >= COMP_COGGING_DEADBAND_RPM)
    {
        iq_fric = (m->speed_ref > 0.0f) ? COMP_COGGING_FRIC_A : -COMP_COGGING_FRIC_A;
    }

    float wm = m->speed_ref * (FOC_TWO_PI / 60.0f);
    float lut_angle = FOC_WrapAngle(m->mech_angle + wm * COMP_COGGING_LEAD_S);
    float gain_lo = 1.0f - Comp_FadeWeight(abs_rpm, COMP_COGGING_LO_FADE_LO_RPM, COMP_COGGING_LO_FADE_HI_RPM);
    float gain_hi = 1.0f - Comp_FadeWeight(abs_rpm, COMP_COGGING_HI_FADE_LO_RPM, COMP_COGGING_HI_FADE_HI_RPM);
    float iq_cog = 0.0f;

    if (gain_lo > 0.0f)
    {
        iq_cog += gain_lo * Cogging_Lookup(cogging_lo_256, COGGING_LO_SIZE, lut_angle);
    }
    if (gain_hi > 0.0f)
    {
        iq_cog += gain_hi * Cogging_Lookup(cogging_hi_1024, COGGING_HI_SIZE, lut_angle);
    }

    float iq_ff = FOC_Clamp(iq_fric + iq_cog, -COMP_COGGING_FF_MAX_A, COMP_COGGING_FF_MAX_A);
    m->iq_ref = FOC_Clamp(m->iq_ref + iq_ff, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
#else
    (void)m;
#endif /* COMP_COGGING_FF_EN */
}

/* 私有函数实现 */

#if COMP_COGGING_FF_EN
/* 半箱对齐周期线性插值查表（表长须为 2 的幂，位掩码自动处理首尾回绕） */
static float Cogging_Lookup(const float *lut, uint32_t size, float angle_rad)
{
    float pos = angle_rad * ((float)size / FOC_TWO_PI) - 0.5f;
    int32_t i0 = (int32_t)floorf(pos);
    float frac = pos - (float)i0;
    uint32_t mask = size - 1U;
    uint32_t idx0 = ((uint32_t)i0) & mask;
    uint32_t idx1 = (idx0 + 1U) & mask;

    return lut[idx0] + frac * (lut[idx1] - lut[idx0]);
}
#endif /* COMP_COGGING_FF_EN */
