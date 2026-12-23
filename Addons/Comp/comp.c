/**
  * @file comp.c
  * @brief 通用 FOC 电流环补偿与 5 个标准插槽入口（交叉解耦 / 6 次 PIR / 延时超前 / 折线死区）
  * @note 架构分工：
  *       1. 1 kHz 慢环（Comp_SpeedOut）计算随转速缓变的系数（ωe、超前角三角函数、PIR 步长与增益）；
  *       2. 20 kHz 快环（Comp_Voltage / Comp_Duty）只做轻量浮点乘加，且与慢环同在 ADC 中断内运行，无跨中断竞态；
  *       3. 本板硬件专属调优（36 阶测速净化、低速调度、齿槽表）隔离在 comp_board.c 中。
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

/* 私有状态（各功能状态紧贴自身逻辑；1 kHz 写系数、20 kHz 读系数，同中断无竞态） */

#if COMP_CURRENT_FF_EN
static float we_rad_s = 0.0f; /*!< 1 kHz 刷新的电角速度 ωe (rad/s) */
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
static float lead_sin = 0.0f; /*!< 延时超前角 sin(ωe·τ)，用于电压与死区参考电流前旋 */
static float lead_cos = 1.0f; /*!< 延时超前角 cos(ωe·τ)，复位值 1 表示零角度旋转 */
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
typedef struct
{
    float v1; /*!< 同相谐振电压状态 (V) */
    float v2; /*!< 滞后 90° 的正交谐振电压状态 (V) */
} PirAxis_t;

static PirAxis_t pir_d; /*!< d 轴 6 次电谐波准谐振器状态 */
static PirAxis_t pir_q; /*!< q 轴 6 次电谐波准谐振器状态 */
static float pir_kr = 0.0f; /*!< 叠加低速淡入与高速淡出后的有效峰值增益 (V/A) */
static float pir_step = 0.0f; /*!< 频率预畸变后的离散步长 2·sin(6·|ωe|·Ts/2) (rad) */
static float pir_sin_phi = 0.0f; /*!< 6 次谐波相位超前正弦 sin(φ6) */
static float pir_cos_phi = 1.0f; /*!< 6 次谐波相位超前余弦 cos(φ6) */
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
/* 开环模式无电流目标，使用一阶低通离散系数 α = (2π·fc·Ts) / (1 + 2π·fc·Ts) 平滑实测 dq 电流 */
#define DEADTIME_OL_LPF_ALPHA ((FOC_TWO_PI * COMP_DEADTIME_OL_LPF_HZ * BSP_FAST_LOOP_DT) / \
                               (1.0f + FOC_TWO_PI * COMP_DEADTIME_OL_LPF_HZ * BSP_FAST_LOOP_DT))

/* 实测死区折线表：相电流幅值 (A) -> 等效死区补偿时间 (ns)，大电流段饱和到芯片死区平台 */
static const float dt_curr_a[] = COMP_DEADTIME_CURR_A;
static const float dt_time_ns[] = COMP_DEADTIME_TIME_NS;
#define DEADTIME_POINT_CNT (sizeof(dt_curr_a) / sizeof(dt_curr_a[0]))
/* 编译期校验：电流表与时间表点数必须一致且至少包含 2 个端点 */
_Static_assert(sizeof(dt_curr_a) == sizeof(dt_time_ns) && DEADTIME_POINT_CNT >= 2U,
               "Deadtime curve table size mismatch");

static float ol_id_lpf = 0.0f; /*!< 开环低通 d 轴电流，用于重构三相电流方向 (A) */
static float ol_iq_lpf = 0.0f; /*!< 开环低通 q 轴电流，用于重构三相电流方向 (A) */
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
  * @note 停机、故障或切换模式时由 Motor_ResetLoops() 调用，确保再次使能时无残留积分、谐振或旋转角
  */
void Comp_Reset(void)
{
#if COMP_CURRENT_FF_EN
    we_rad_s = 0.0f;
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
    /* 复位为单位旋转（0 rad：sin=0, cos=1），避免下次首拍电压被错误偏转 */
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
  * @brief 20 kHz 电压层补偿：交叉解耦与反电势 -> 6 次 PIR -> 延时超前旋转
  * @param m 电机句柄（读取 id/iq 与参考值，原地修正 m->ud 与 m->uq）
  * @note 顺序不可随意调换：延时超前旋转必须放在最后，统一将合成后的总电压矢量前旋 Δθ
  */
void Comp_Voltage(Motor_t *m)
{
    /* 开环强拖直接输出固定电压，不执行闭环电压补偿 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        return;
    }

#if COMP_CURRENT_FF_EN
    /*
     * 1. 交叉解耦与反电势前馈：
     *    PMSM 在旋转 dq 坐标系下的稳态电压方程为：
     *      ud = Rs*id - we*Lq*iq
     *      uq = Rs*iq + we*(Ld*id + psi)
     *    提前把旋转耦合项 (-we*Lq*iq、+we*Ld*id) 和永磁体反电势 (+we*psi) 补上后，
     *    电流环 PI 只需处理纯一阶 RL 负载与微小误差；使用参考电流 id_ref/iq_ref 可避免把 ADC 噪声引入前馈。
     */
    m->ud -= we_rad_s * m->lq * m->iq_ref;
    m->uq += we_rad_s * (m->ld * m->id_ref + m->flux_linkage);
#endif /* COMP_CURRENT_FF_EN */

#if COMP_PIR_6TH_EN
    /*
     * 2. 并联 6 次准谐振器（QPR / PIR）：
     *    三相逆变器死区与反电势 5、7 次谐波经 Park 变换到同步 dq 坐标系后，均叠加为 6 次电谐波；
     *    在 PI 并联支路中只对 6·|we| 频点提供高增益，可定点抑制 6 次电流脉动而不恶化阶跃响应。
     */
    m->ud += Pir6th_Step(&pir_d, m->id_ref - m->id);
    m->uq += Pir6th_Step(&pir_q, m->iq_ref - m->iq);
#endif /* COMP_PIR_6TH_EN */

#if COMP_ANGLE_DELAY_EN
    /*
     * 3. 采样到 PWM 生效的延时超前补偿：
     *    从 ADC 采样到下拍 PWM 中心输出存在总延时 τ，期间转子继续转过 Δθ = we * τ。
     *    对 (ud, uq) 做正向二维旋转 Δθ，数学上与反 Park 直接使用 (θ + Δθ) 严格等价，
     *    好处是 motor.c 只需调用一次 CORDIC 计算 θ 的正余弦，完全无需感知延时超前。
     */
    float ud0 = m->ud;
    float uq0 = m->uq;
    m->ud = ud0 * lead_cos - uq0 * lead_sin;
    m->uq = ud0 * lead_sin + uq0 * lead_cos;
#endif /* COMP_ANGLE_DELAY_EN */
}

/**
  * @brief 20 kHz 占空比层补偿：按三相参考电流大小与方向叠加逆变器死区占空比
  * @param m 电机句柄（原地修正 m->duty_a / duty_b / duty_c）
  * @param sin_t 当前换相电角度正弦值
  * @param cos_t 当前换相电角度余弦值
  * @note 死区物理机理：上下管死区期间，体二极管续流使相电压在 i > 0 时被拉低（需补正占空比），
  *       在 i < 0 时被抬高（需补负占空比）。用参考电流替代实测电流可避免过零处被 ADC 纹波抖翻符号。
  */
void Comp_Duty(Motor_t *m, float sin_t, float cos_t)
{
#if COMP_DEADTIME_EN
    float id_ref = m->id_ref;
    float iq_ref = m->iq_ref;

    /* 1. 开环模式无闭环电流给定，改用低通滤波后的实测 dq 电流重构平滑电流矢量 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        ol_id_lpf += DEADTIME_OL_LPF_ALPHA * (m->id - ol_id_lpf);
        ol_iq_lpf += DEADTIME_OL_LPF_ALPHA * (m->iq - ol_iq_lpf);
        id_ref = ol_id_lpf;
        iq_ref = ol_iq_lpf;
    }

    /* 2. 将参考电流同步前旋 Δθ 对齐 PWM 中心时刻，再经反 Park + 反 Clarke 还原三相电流 */
#if COMP_ANGLE_DELAY_EN
    float id0 = id_ref;
    float iq0 = iq_ref;
    id_ref = id0 * lead_cos - iq0 * lead_sin;
    iq_ref = id0 * lead_sin + iq0 * lead_cos;
#endif /* COMP_ANGLE_DELAY_EN */

    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_InvPark(id_ref, iq_ref, sin_t, cos_t, &i_alpha, &i_beta);

    /* 标准等幅值反 Clarke：ia = i_alpha, ib/ic = -0.5*i_alpha ± (√3/2)*i_beta */
    float ia_ref = i_alpha;
    float ib_ref = -0.5f * i_alpha + FOC_SQRT3_HALF * i_beta;
    float ic_ref = -0.5f * i_alpha - FOC_SQRT3_HALF * i_beta;

    /* 3. 按各相电流幅值查折线表叠加死区占空比，并重新限幅在 [0, 1] 合法区间内 */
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
  * @note 启用板级测速净化或低速调度时，此处会用净化滤波后的转速覆盖 motor.c 的基础差分 m->speed_rpm
  */
void Comp_SpeedIn(Motor_t *m)
{
    CompBoard_SpeedIn(m);
}

/**
  * @brief 1 kHz 外环输出：叠加速度前馈，并刷新 20 kHz 电流环补偿所需的缓变系数
  * @param m 电机句柄
  * @note 将三角函数、转速窗权重的计算降频到 1 kHz，使 20 kHz 快环零额外三角开销
  */
void Comp_SpeedOut(Motor_t *m)
{
    /* 1. 叠加本板专属速度环前馈（库仑摩擦 + 双频段齿槽 LUT） */
    CompBoard_SpeedFF(m);

    /* 2. 开环模式下清零全部闭环补偿系数，保证退出闭环后不残留旧转速参数 */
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

    /* 3. 由机械转速换算电角速度：ωe = rpm * (2π/60) * 极对数 */
#if COMP_CURRENT_FF_EN || COMP_ANGLE_DELAY_EN || COMP_PIR_6TH_EN
    float we = m->speed_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
#endif /* COMP_CURRENT_FF_EN || COMP_ANGLE_DELAY_EN || COMP_PIR_6TH_EN */

#if COMP_CURRENT_FF_EN
    we_rad_s = we;
#endif /* COMP_CURRENT_FF_EN */

#if COMP_ANGLE_DELAY_EN
    /* 4. 计算延时超前角 Δθ = ωe·τ（限幅 ±0.5 rad ≈ ±28.6°，防止极端飞车时过旋转） */
    float lead_rad = FOC_Clamp(we * COMP_ANGLE_DELAY_S, -0.5f, 0.5f);
    FOC_SinCos(lead_rad, &lead_sin, &lead_cos);
#endif /* COMP_ANGLE_DELAY_EN */

#if COMP_PIR_6TH_EN
    /*
     * 5. 刷新 6 次 PIR 的转速窗权重、预畸变频率步长与相位超前：
     *    - 低速淡入（gain_in）：零速附近 6ωe → 0，退化为直流增益会与 PI 积分抢控制权，必须退出；
     *    - 高速淡出（gain_out）：高速时 6 次频率逼近电流环带宽上限，相位裕度恶化，必须平滑撤出；
     *    - 频率预畸变 2·sin(0.5·ω6·Ts)：抵消辛欧拉离散在高频段的谐振峰频偏；
     *    - 相位超前 φ6（限幅 1.05 rad ≈ 60°）：抵消数字延时与 RL 负载在 6 次频率处的相位滞后。
     */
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
/*
 * 单轴 6 次准谐振器：双积分器 SOGI（辛欧拉离散）+ 正交合成相位超前。
 * 连续传递函数：Gr(s) = (2·Kr·ωc·s) / (s^2 + 2·ωc·s + ω0^2)，ω0 = 6·|ωe|。
 * 辛欧拉要点：先更新 v1，再用“更新后的新 v1”更新 v2，保证无阻尼离散极点严格落在单位圆上而不发散。
 */
static float Pir6th_Step(PirAxis_t *p, float err_a)
{
    /* 超出有效转速窗时清零内部振荡状态，避免低速或高速重新切入时带出历史残余电压 */
    if (pir_kr <= 0.0f)
    {
        p->v1 = 0.0f;
        p->v2 = 0.0f;
        return 0.0f;
    }

    /* 准谐振阻尼步长 2·ωc·Ts：适当加宽谐振带宽 ωc，容忍电机瞬态转速波动 */
    float damp = 2.0f * COMP_PIR_WC_RAD_S * BSP_FAST_LOOP_DT;

    /* 第 1 步：更新同相谐振分量 v1 并限幅抗饱和 */
    p->v1 = FOC_Clamp(p->v1 + damp * (pir_kr * err_a - p->v1) - pir_step * p->v2, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);
    /* 第 2 步：用最新 v1 更新正交滞后分量 v2（辛欧拉保能量结构） */
    p->v2 = FOC_Clamp(p->v2 + pir_step * p->v1, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);

    /* 第 3 步：在谐振频点处 v2 天然滞后 v1 90°（v2 ≈ -j·v1），故 cos·v1 - sin·v2 即向前超前 φ6 */
    float u_out = p->v1 * pir_cos_phi - p->v2 * pir_sin_phi;
    return FOC_Clamp(u_out, -COMP_PIR_MAX_V, COMP_PIR_MAX_V);
}
#endif /* COMP_PIR_6TH_EN */

#if COMP_DEADTIME_EN
/*
 * 单相参考电流 -> 带符号死区补偿占空比：
 * 1. 大电流（|i| >= 末拐点）：直接命中饱和平台，零循环、零除法；
 * 2. 过零小电流区：因开关结电容与上升沿斜率，死区电压并非理想阶跃，按实测折线线性插值平滑过渡；
 * 3. 将补偿时间 (ns) 换算为占空比 ns * 1e-9 * f_pwm，并赋予与相电流相同的正负号。
 */
static float Deadtime_Duty(float i_phase)
{
    float abs_i = fabsf(i_phase);
    float ns = dt_time_ns[DEADTIME_POINT_CNT - 1U];

    /* 仅在过零过渡区内遍历折线段进行线性插值 */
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
