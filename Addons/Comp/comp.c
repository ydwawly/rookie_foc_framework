/**
 * @file  comp.c
 * @brief FOC 进阶补偿实现（20 kHz 电压/死区补偿 + 1 kHz 速度净化/前馈/预计算）
 */
#include "comp.h"
#include <math.h>
#if COMP_COGGING_FF_EN
#include "cogging_table.h"
#endif /* COMP_COGGING_FF_EN */

/* 1 kHz 写、20 kHz 读，同中断无竞态 */
static CompCache_t cache = { .cos_lead = 1.0f };
static CompHist_t hist;

/* 内部小工具 */
static inline float MinF(float a, float b)
{
    return (a > b) ? b : a;
}

static inline float FadeWeight(float x, float lo, float hi)
{
    if (x <= lo)
    {
        return 0.0f;
    }

    if (x >= hi)
    {
        return 1.0f;
    }

    return (x - lo) / (hi - lo);
}

#if COMP_DEADTIME_EN
/* 单相电流 -> 带符号死区占空比（凹三段等价 4 条直线取最小，无查表） */
static inline float DeadtimeDuty(float i_phase)
{
    float abs_i = fabsf(i_phase);
#if COMP_DT_USE_3SEG
    float d12 = MinF(abs_i * COMP_DT_SLOPE1, COMP_DT_BIAS2 + abs_i * COMP_DT_SLOPE2);
    float d34 = MinF(COMP_DT_BIAS3 + abs_i * COMP_DT_SLOPE3, COMP_DT_D3);
    float duty = MinF(d12, d34);
#else
    float duty = MinF(abs_i * COMP_DT_SIMPLE_SLOPE, COMP_DT_SIMPLE_D);
#endif /* COMP_DT_USE_3SEG */

    return (i_phase < 0.0f) ? -duty : duty;
}
#endif /* COMP_DEADTIME_EN */

#if COMP_COGGING_FF_EN
/* 半箱对齐周期线性插值查表（表长须为 2 的幂） */
static inline float LookupHalfBin(const float *lut, uint32_t size, float angle)
{
    float pos = angle * ((float)size / FOC_TWO_PI) - 0.5f;
    int32_t i0 = (int32_t)floorf(pos);
    float frac = pos - (float)i0;
    uint32_t mask = size - 1U;
    uint32_t idx0 = ((uint32_t)i0) & mask;
    uint32_t idx1 = (idx0 + 1U) & mask;

    return lut[idx0] + frac * (lut[idx1] - lut[idx0]);
}
#endif /* COMP_COGGING_FF_EN */

#if COMP_PIR_6TH_EN
/* 单轴 6 次准谐振器（SOGI 辛欧拉离散 + 正交合成相位超前） */
static inline float Pir6thStep(CompPirAxis_t *ax, float err)
{
    if (cache.pir_kr_eff <= 0.0f)
    {
        ax->v1 = 0.0f;
        ax->v2 = 0.0f;
        return 0.0f;
    }

    float damp_dt = 2.0f * COMP_PIR_WC_RAD_S * BSP_FAST_LOOP_DT;

    ax->v1 += damp_dt * (cache.pir_kr_eff * err - ax->v1) - cache.pir_w6_dt * ax->v2;
    ax->v1 = FOC_Clamp(ax->v1, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);

    ax->v2 += cache.pir_w6_dt * ax->v1;
    ax->v2 = FOC_Clamp(ax->v2, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);

    float u_res = ax->v1 * cache.pir_cos_phi - ax->v2 * cache.pir_sin_phi;
    return FOC_Clamp(u_res, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);
}
#endif /* COMP_PIR_6TH_EN */

/* 对外函数 */

/**
  * @brief 复位全部补偿模块的缓存与历史状态
  */
void Comp_Reset(void)
{
    cache.we_ld = 0.0f;
    cache.we_lq = 0.0f;
    cache.we_psi = 0.0f;
    cache.sin_lead = 0.0f;
    cache.cos_lead = 1.0f;

    hist.ol_id_lpf = 0.0f;
    hist.ol_iq_lpf = 0.0f;
    hist.spd_inited = false;
    hist.prev_spd_ang = 0.0f;
    hist.spd_lpf = 0.0f;
    hist.vel_inited = false;
    hist.prev_vel_ref = 0.0f;
#if COMP_PIR_6TH_EN
    cache.pir_w6_dt = 0.0f;
    cache.pir_sin_phi = 0.0f;
    cache.pir_cos_phi = 1.0f;
    cache.pir_kr_eff = 0.0f;
    hist.pir_d.v1 = 0.0f;
    hist.pir_d.v2 = 0.0f;
    hist.pir_q.v1 = 0.0f;
    hist.pir_q.v2 = 0.0f;
#endif /* COMP_PIR_6TH_EN */
}

/**
  * @brief 20 kHz 电压层补偿：交叉解耦、6 次 PIR、反电势前馈、延时超前与电压圆限幅
  * @param m 电机句柄
  */
void Comp_Voltage(Motor_t *m)
{
    if (m->mode != CTRL_MODE_OPENLOOP)
    {
#if COMP_CURRENT_FF_EN
        /* ud = R·id + Ld·did/dt - ωe·Lq·iq，uq = R·iq + Lq·diq/dt + ωe·Ld·id + ωe·ψf */
        m->ud -= cache.we_lq * m->iq_ref;
        m->uq += cache.we_ld * m->id_ref + cache.we_psi;
#endif /* COMP_CURRENT_FF_EN */

#if COMP_PIR_6TH_EN
        m->ud += Pir6thStep(&hist.pir_d, m->id_ref - m->id);
        m->uq += Pir6thStep(&hist.pir_q, m->iq_ref - m->iq);
#endif /* COMP_PIR_6TH_EN */

#if COMP_ANGLE_DELAY_EN
        /* 等价于 InvPark 使用超前电角 θ + Δθ */
        float ud_old = m->ud;
        float uq_old = m->uq;

        m->ud = ud_old * cache.cos_lead - uq_old * cache.sin_lead;
        m->uq = ud_old * cache.sin_lead + uq_old * cache.cos_lead;
#endif /* COMP_ANGLE_DELAY_EN */
    }

#if COMP_VOLT_CIRCLE_EN
    /* 等比例圆限幅，不偏转电压矢量相位 */
    float u_max = FOC_MaxPhaseVolt(m->vbus, BSP_PWM_DUTY_MARGIN);
    float u_sq = m->ud * m->ud + m->uq * m->uq;

    if (u_max > 0.0f && u_sq > (u_max * u_max))
    {
        float scale = u_max / sqrtf(u_sq);

        m->ud *= scale;
        m->uq *= scale;
    }
#endif /* COMP_VOLT_CIRCLE_EN */
}

/**
  * @brief 20 kHz 占空比层补偿：按三相参考电流方向叠加死区
  * @param m 电机句柄
  * @param sin_t 当前电角度正弦值
  * @param cos_t 当前电角度余弦值
  */
void Comp_Duty(Motor_t *m, float sin_t, float cos_t)
{
#if COMP_DEADTIME_EN
    float id_ref = m->id_ref;
    float iq_ref = m->iq_ref;

    /* 开环无电流指令，用 2 Hz 低通实测 dq 电流重构方向 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        hist.ol_id_lpf += COMP_DT_OL_LPF_K * (m->id - hist.ol_id_lpf);
        hist.ol_iq_lpf += COMP_DT_OL_LPF_K * (m->iq - hist.ol_iq_lpf);
        id_ref = hist.ol_id_lpf;
        iq_ref = hist.ol_iq_lpf;
    }

#if COMP_ANGLE_DELAY_EN
    float id_advanced = id_ref * cache.cos_lead - iq_ref * cache.sin_lead;
    iq_ref = id_ref * cache.sin_lead + iq_ref * cache.cos_lead;
    id_ref = id_advanced;
#endif /* COMP_ANGLE_DELAY_EN */

    float i_alpha = id_ref * cos_t - iq_ref * sin_t;
    float i_beta = id_ref * sin_t + iq_ref * cos_t;
    float half_a = -0.5f * i_alpha;
    float sqrt3_b = FOC_SQRT3_HALF * i_beta;

    m->duty_a = FOC_Clamp(m->duty_a + DeadtimeDuty(i_alpha), 0.0f, 1.0f);
    m->duty_b = FOC_Clamp(m->duty_b + DeadtimeDuty(half_a + sqrt3_b), 0.0f, 1.0f);
    m->duty_c = FOC_Clamp(m->duty_c + DeadtimeDuty(half_a - sqrt3_b), 0.0f, 1.0f);
#else
    (void)m;
    (void)sin_t;
    (void)cos_t;
#endif /* COMP_DEADTIME_EN */
}

/**
  * @brief 1 kHz 速度环输入补偿：低速增益调度与 VCE2755Q 36 阶测速净化
  * @param m 电机句柄
  */
void Comp_SpeedIn(Motor_t *m)
{
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
    float ref_rpm = 0.0f;

    if (m->state == MOTOR_STATE_RUN)
    {
        ref_rpm = (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION) ? m->vel_ref : ((m->mode == CTRL_MODE_TORQUE && hist.spd_inited) ? hist.spd_lpf : m->speed_rpm);
    }

    float abs_rpm = fabsf(ref_rpm);
    float tau_lpf = SPEED_LPF_TAU_S;

    /* 低速高刚度 -> 中高速平滑退回 */
#if COMP_SPEED_SCHED_EN
    float w_hi = FadeWeight(abs_rpm, COMP_SPEED_SCHED_LO_RPM, COMP_SPEED_SCHED_HI_RPM);

    tau_lpf = COMP_SPEED_LOW_TAU_S + w_hi * (SPEED_LPF_TAU_S - COMP_SPEED_LOW_TAU_S);

    if (m->state == MOTOR_STATE_RUN &&
        (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION))
    {
        m->pid_speed.kp = COMP_SPEED_LOW_KP + w_hi * (SPEED_LOOP_KP - COMP_SPEED_LOW_KP);
        m->pid_speed.ki = COMP_SPEED_LOW_KI + w_hi * (SPEED_LOOP_KI - COMP_SPEED_LOW_KI);
    }
#endif /* COMP_SPEED_SCHED_EN */

    float spd_ang = m->mech_angle;

#if COMP_SPEED_H36_EN
    float w_h36 = FadeWeight(abs_rpm, COMP_H36_FADE_LO_RPM, COMP_H36_FADE_HI_RPM);

    if (w_h36 > 0.0f)
    {
        float amp = COMP_H36_AMP0_RAD + COMP_H36_AMP_K_RAD_RPM * abs_rpm;
        float wm = ref_rpm * (FOC_TWO_PI / 60.0f);
        float arg = 36.0f * (m->mech_angle + wm * COMP_H36_LEAD_S) + COMP_H36_PHASE_RAD;
        float s36 = 0.0f;
        float c36 = 0.0f;

        FOC_SinCos(arg, &s36, &c36);
        spd_ang = FOC_WrapAngle(m->mech_angle - w_h36 * amp * c36);
    }
#endif /* COMP_SPEED_H36_EN */

    if (!hist.spd_inited)
    {
        hist.prev_spd_ang = spd_ang;
        hist.spd_lpf = m->speed_rpm;
        hist.spd_inited = true;
    }
    else
    {
        float d_ang = FOC_WrapPi(spd_ang - hist.prev_spd_ang);
        float raw_rpm = (d_ang / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float lpf_k = SLOW_LOOP_DT / (tau_lpf + SLOW_LOOP_DT);

        hist.prev_spd_ang = spd_ang;
        hist.spd_lpf += lpf_k * (raw_rpm - hist.spd_lpf);
        m->speed_rpm = hist.spd_lpf;
    }
#else
    (void)m;
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */
}

/**
  * @brief 1 kHz 速度环输出补偿：齿槽/摩擦/加速度前馈与 20 kHz 缓变缓存刷新
  * @param m 电机句柄
  */
void Comp_SpeedOut(Motor_t *m)
{
    if (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION)
    {
        float iq_ff = 0.0f;

#if COMP_COGGING_FF_EN
        float abs_rpm = fabsf(m->vel_ref);
        float iq_fric = 0.0f;

        if (abs_rpm >= COMP_COGGING_DEADBAND_RPM)
        {
            iq_fric = (m->vel_ref > 0.0f) ? COMP_COGGING_FRIC_A : -COMP_COGGING_FRIC_A;
        }

        float wm = m->vel_ref * (FOC_TWO_PI / 60.0f);
        float lut_ang = FOC_WrapAngle(m->mech_angle + wm * COMP_COGGING_LEAD_S);
        float w_lo = 1.0f - FadeWeight(abs_rpm, COMP_COGGING_LO_FADE_LO_RPM, COMP_COGGING_LO_FADE_HI_RPM);
        float w_hi = 1.0f - FadeWeight(abs_rpm, COMP_COGGING_HI_FADE_LO_RPM, COMP_COGGING_HI_FADE_HI_RPM);
        float iq_cog = 0.0f;

        if (w_lo > 0.0f)
        {
            iq_cog += w_lo * LookupHalfBin(cogging_lo_256, COMP_COGGING_LO_SIZE, lut_ang);
        }

        if (w_hi > 0.0f)
        {
            iq_cog += w_hi * LookupHalfBin(cogging_hi_1024, COMP_COGGING_HI_SIZE, lut_ang);
        }

        iq_ff += FOC_Clamp(iq_fric + iq_cog, -COMP_COGGING_FF_MAX_A, COMP_COGGING_FF_MAX_A);
#endif /* COMP_COGGING_FF_EN */

#if COMP_ACCEL_FF_EN
        if (!hist.vel_inited)
        {
            hist.prev_vel_ref = m->vel_ref;
            hist.vel_inited = true;
        }
        else
        {
            float accel = (m->vel_ref - hist.prev_vel_ref) / SLOW_LOOP_DT;

            hist.prev_vel_ref = m->vel_ref;
            iq_ff += FOC_Clamp(COMP_ACCEL_FF_GAIN * accel,
                               -COMP_ACCEL_FF_MAX_A, COMP_ACCEL_FF_MAX_A);
        }
#endif /* COMP_ACCEL_FF_EN */

        m->iq_ref = FOC_Clamp(m->iq_ref + iq_ff, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
    }

    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        cache.we_ld = 0.0f;
        cache.we_lq = 0.0f;
        cache.we_psi = 0.0f;
        cache.sin_lead = 0.0f;
        cache.cos_lead = 1.0f;
#if COMP_PIR_6TH_EN
        cache.pir_kr_eff = 0.0f;
#endif /* COMP_PIR_6TH_EN */
    }
    else
    {
        float we = m->speed_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;

        cache.we_ld = we * m->ld;
        cache.we_lq = we * m->lq;
        cache.we_psi = we * m->flux_linkage;

#if COMP_ANGLE_DELAY_EN
        float lead = FOC_Clamp(we * COMP_ANGLE_DELAY_S, -0.5f, 0.5f);

        FOC_SinCos(lead, &cache.sin_lead, &cache.cos_lead);
#else
        cache.sin_lead = 0.0f;
        cache.cos_lead = 1.0f;
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
        float abs_rpm = fabsf(m->speed_rpm);
        float w_in = FadeWeight(abs_rpm, COMP_PIR_MIN_LO_RPM, COMP_PIR_MIN_HI_RPM);
        float w_out = 1.0f - FadeWeight(abs_rpm, COMP_PIR_MAX_LO_RPM, COMP_PIR_MAX_HI_RPM);
        float w6 = 6.0f * fabsf(we);
        float phi6 = FOC_Clamp(w6 * COMP_PIR_LEAD_S, 0.0f, 1.05f);

        cache.pir_w6_dt = 2.0f * sinf(0.5f * w6 * BSP_FAST_LOOP_DT);
        cache.pir_kr_eff = COMP_PIR_KR * w_in * w_out;
        FOC_SinCos(phi6, &cache.pir_sin_phi, &cache.pir_cos_phi);
#endif /* COMP_PIR_6TH_EN */
    }
}
