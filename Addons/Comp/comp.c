/**
  * @file comp.c
  * @brief 通用 FOC 电流环补偿与 5 个标准插槽入口（交叉解耦 / 6 次 PIR / 延时超前 / 折线死区）
  */

/* Includes */
#include "comp.h"
#include "comp_board.h"
#include "comp_config.h"
#include "motor_config.h"
#include "bsp_config.h"
#include "foc_math.h"
#include <math.h>
#include <stdint.h>

/* 私有状态（各功能状态紧贴自身逻辑，1 kHz 写、20 kHz 读，同中断无竞态） */

#if COMP_CURRENT_FF_EN
static float we_rad_s = 0.0f; /*!< 电角速度 ωe (rad/s) */
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
static float lead_sin = 0.0f; /*!< 延时超前角 sin(ωe·τ) */
static float lead_cos = 1.0f; /*!< 延时超前角 cos(ωe·τ) */
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
typedef struct
{
    float v1; /*!< 同相谐振电压 (V) */
    float v2; /*!< 滞后 90° 正交电压 (V) */
} PirAxis_t;

static PirAxis_t pir_d; /*!< d 轴 6 次准谐振器 */
static PirAxis_t pir_q; /*!< q 轴 6 次准谐振器 */
static float pir_kr = 0.0f; /*!< 叠加转速窗权重后的有效增益 (V/A) */
static float pir_step = 0.0f; /*!< 预畸变离散步长 2·sin(6·|ωe|·Ts/2) (rad) */
static float pir_sin_phi = 0.0f; /*!< 6 次谐波相位超前 sin(φ6) */
static float pir_cos_phi = 1.0f; /*!< 6 次谐波相位超前 cos(φ6) */
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
#define DEADTIME_OL_LPF_ALPHA ((FOC_TWO_PI * COMP_DEADTIME_OL_LPF_HZ * BSP_FAST_LOOP_DT) / \
                               (1.0f + FOC_TWO_PI * COMP_DEADTIME_OL_LPF_HZ * BSP_FAST_LOOP_DT))

static const float dt_curr_a[] = COMP_DEADTIME_CURR_A;
static const float dt_time_ns[] = COMP_DEADTIME_TIME_NS;
#define DEADTIME_POINT_CNT (sizeof(dt_curr_a) / sizeof(dt_curr_a[0]))
_Static_assert(sizeof(dt_curr_a) == sizeof(dt_time_ns) && DEADTIME_POINT_CNT >= 2U,
               "Deadtime curve table size mismatch");

static float ol_id_lpf = 0.0f; /*!< 开环低通 d 轴电流 (A) */
static float ol_iq_lpf = 0.0f; /*!< 开环低通 q 轴电流 (A) */
#endif /* COMP_DEADTIME_EN */

/* 私有函数声明（仅封装多轴/多相复用的核心算法） */
#if COMP_PIR_6TH_EN
static float Pir6th_Step(PirAxis_t *p, float err_a);
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
static float Deadtime_Duty(float i_phase);
#endif /* COMP_DEADTIME_EN */

/* 对外函数 */

/**
  * @brief 复位全部补偿状态（含板级速度调优状态）
  */
void Comp_Reset(void)
{
#if COMP_CURRENT_FF_EN
    we_rad_s = 0.0f;
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
    lead_sin = 0.0f;
    lead_cos = 1.0f;
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
    pir_d.v1 = 0.0f;
    pir_d.v2 = 0.0f;
    pir_q.v1 = 0.0f;
    pir_q.v2 = 0.0f;
    pir_kr = 0.0f;
    pir_step = 0.0f;
    pir_sin_phi = 0.0f;
    pir_cos_phi = 1.0f;
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
    ol_id_lpf = 0.0f;
    ol_iq_lpf = 0.0f;
#endif /* COMP_DEADTIME_EN */

    CompBoard_Reset();
}

/**
  * @brief 20 kHz 电压层补偿：交叉解耦与反电势 -> 6 次 PIR -> 延时超前
  * @param m 电机句柄
  */
void Comp_Voltage(Motor_t *m)
{
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        return;
    }

#if COMP_CURRENT_FF_EN
    /* 抵消旋转坐标系的交叉耦合项与反电势：ud = -we*Lq*iq, uq = we*(Ld*id + psi) */
    m->ud -= we_rad_s * m->lq * m->iq_ref;
    m->uq += we_rad_s * (m->ld * m->id_ref + m->flux_linkage);
#endif /* COMP_CURRENT_FF_EN */

#if COMP_PIR_6TH_EN
    /* 并联 6 次准谐振器，抑制相电流 5/7 次谐波 */
    m->ud += Pir6th_Step(&pir_d, m->id_ref - m->id);
    m->uq += Pir6th_Step(&pir_q, m->iq_ref - m->iq);
#endif /* COMP_PIR_6TH_EN */

#if COMP_ANGLE_DELAY_EN
    /* 旋转 (ud, uq) 超前 Δθ，等效于反 Park 使用电角度 θ + Δθ */
    float ud0 = m->ud;
    float uq0 = m->uq;
    m->ud = ud0 * lead_cos - uq0 * lead_sin;
    m->uq = ud0 * lead_sin + uq0 * lead_cos;
#endif /* COMP_ANGLE_DELAY_EN */
}

/**
  * @brief 20 kHz 占空比层补偿：按三相参考电流大小与方向叠加死区占空比
  * @param m 电机句柄
  * @param sin_t 当前换相电角度正弦值
  * @param cos_t 当前换相电角度余弦值
  */
void Comp_Duty(Motor_t *m, float sin_t, float cos_t)
{
#if COMP_DEADTIME_EN
    float id_ref = m->id_ref;
    float iq_ref = m->iq_ref;

    /* 1. 开环没有电流目标，用低通滤波后的实测 dq 电流代表电流方向 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        ol_id_lpf += DEADTIME_OL_LPF_ALPHA * (m->id - ol_id_lpf);
        ol_iq_lpf += DEADTIME_OL_LPF_ALPHA * (m->iq - ol_iq_lpf);
        id_ref = ol_id_lpf;
        iq_ref = ol_iq_lpf;
    }

    /* 2. 对齐 PWM 中心时刻的电角度，并经反 Park + 反 Clarke 还原三相参考电流 */
#if COMP_ANGLE_DELAY_EN
    float id0 = id_ref;
    float iq0 = iq_ref;
    id_ref = id0 * lead_cos - iq0 * lead_sin;
    iq_ref = id0 * lead_sin + iq0 * lead_cos;
#endif /* COMP_ANGLE_DELAY_EN */

    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_InvPark(id_ref, iq_ref, sin_t, cos_t, &i_alpha, &i_beta);

    float ia_ref = i_alpha;
    float ib_ref = -0.5f * i_alpha + FOC_SQRT3_HALF * i_beta;
    float ic_ref = -0.5f * i_alpha - FOC_SQRT3_HALF * i_beta;

    /* 3. 按每相电流查折线叠加死区占空比 */
    m->duty_a = FOC_Clamp(m->duty_a + Deadtime_Duty(ia_ref), 0.0f, 1.0f);
    m->duty_b = FOC_Clamp(m->duty_b + Deadtime_Duty(ib_ref), 0.0f, 1.0f);
    m->duty_c = FOC_Clamp(m->duty_c + Deadtime_Duty(ic_ref), 0.0f, 1.0f);
#else
    (void)m;
    (void)sin_t;
    (void)cos_t;
#endif /* COMP_DEADTIME_EN */
}

/**
  * @brief 1 kHz 外环输入：委托板级模块执行低速增益调度与 36 阶测速净化
  * @param m 电机句柄
  * @note 启用板级测速净化或低速调度时，此处会用净化滤波后的转速覆盖基础差分 m->speed_rpm
  */
void Comp_SpeedIn(Motor_t *m)
{
    CompBoard_SpeedIn(m);
}

/**
  * @brief 1 kHz 外环输出：叠加速度前馈，并刷新 20 kHz 电流环补偿所需的缓变系数
  * @param m 电机句柄
  */
void Comp_SpeedOut(Motor_t *m)
{
    /* 1. 本板专属速度环前馈（齿槽 LUT + 库仑摩擦） */
    CompBoard_SpeedFF(m);

    /* 2. 刷新 20 kHz 电流环补偿系数（开环模式全部归零/置单位旋转） */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
#if COMP_CURRENT_FF_EN
        we_rad_s = 0.0f;
#endif /* COMP_CURRENT_FF_EN */
#if COMP_ANGLE_DELAY_EN
        lead_sin = 0.0f;
        lead_cos = 1.0f;
#endif /* COMP_ANGLE_DELAY_EN */
#if COMP_PIR_6TH_EN
        pir_kr = 0.0f;
#endif /* COMP_PIR_6TH_EN */
        return;
    }

#if COMP_CURRENT_FF_EN || COMP_ANGLE_DELAY_EN || COMP_PIR_6TH_EN
    float we = m->speed_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
#endif /* COMP_CURRENT_FF_EN || COMP_ANGLE_DELAY_EN || COMP_PIR_6TH_EN */

#if COMP_CURRENT_FF_EN
    we_rad_s = we;
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
    float lead_rad = FOC_Clamp(we * COMP_ANGLE_DELAY_S, -0.5f, 0.5f);
    FOC_SinCos(lead_rad, &lead_sin, &lead_cos);
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
    float abs_rpm = fabsf(m->speed_rpm);
    float gain_in = Comp_FadeWeight(abs_rpm, COMP_PIR_MIN_LO_RPM, COMP_PIR_MIN_HI_RPM);
    float gain_out = 1.0f - Comp_FadeWeight(abs_rpm, COMP_PIR_MAX_LO_RPM, COMP_PIR_MAX_HI_RPM);
    float w6 = 6.0f * fabsf(we);
    float phi6 = FOC_Clamp(w6 * COMP_PIR_LEAD_S, 0.0f, 1.05f);

    pir_kr = COMP_PIR_KR * gain_in * gain_out;
    pir_step = 2.0f * sinf(0.5f * w6 * BSP_FAST_LOOP_DT);
    FOC_SinCos(phi6, &pir_sin_phi, &pir_cos_phi);
#endif /* COMP_PIR_6TH_EN */
}

/* 私有函数实现 */

#if COMP_PIR_6TH_EN
/* 单轴 6 次准谐振器：SOGI 辛欧拉离散 + 正交合成相位超前 */
static float Pir6th_Step(PirAxis_t *p, float err_a)
{
    if (pir_kr <= 0.0f)
    {
        p->v1 = 0.0f;
        p->v2 = 0.0f;
        return 0.0f;
    }

    float damp = 2.0f * COMP_PIR_WC_RAD_S * BSP_FAST_LOOP_DT;

    p->v1 = FOC_Clamp(p->v1 + damp * (pir_kr * err_a - p->v1) - pir_step * p->v2,-COMP_PIR_MAX_V, COMP_PIR_MAX_V);
    p->v2 = FOC_Clamp(p->v2 + pir_step * p->v1,-COMP_PIR_MAX_V, COMP_PIR_MAX_V);

    /* v2 滞后 v1 90°，cos·v1 - sin·v2 即向前超前相位 φ6 */
    float u_out = p->v1 * pir_cos_phi - p->v2 * pir_sin_phi;
    return FOC_Clamp(u_out, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);
}
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
/* 单相电流 -> 带符号死区占空比：按实测折线平滑过渡，大电流直接命中饱和平台 */
static float Deadtime_Duty(float i_phase)
{
    float abs_i = fabsf(i_phase);
    float ns = dt_time_ns[DEADTIME_POINT_CNT - 1U];

    if (abs_i < dt_curr_a[DEADTIME_POINT_CNT - 1U])
    {
        for (uint32_t k = 0U; k < (DEADTIME_POINT_CNT - 1U); ++k)
        {
            if (abs_i <= dt_curr_a[k + 1U])
            {
                float ratio = (abs_i - dt_curr_a[k]) / (dt_curr_a[k + 1U] - dt_curr_a[k]);
                ns = dt_time_ns[k] + ratio * (dt_time_ns[k + 1U] - dt_time_ns[k]);
                break;
            }
        }
    }

    float duty = ns * (1.0e-9f * BSP_PWM_FREQ_HZ);
    return (i_phase < 0.0f) ? -duty : duty;
}
#endif /* COMP_DEADTIME_EN */
