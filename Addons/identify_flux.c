/**
  ******************************************************************************
  * @file    identify_flux.c
  * @brief   永磁磁链自动辨识实现（双速差分法）。
  *          状态机流程：升速低速点 → 稳态等待 → 固定行程采样 →
  *          升速高速点 → 稳态等待 → 固定行程采样 → 降速停止 → 离线解算。
  * @note    复用标准速度/电流闭环（由 MotorCalib 调度器接入），
  *          中断侧只做状态推进与加权累加，磁链解算在主循环执行；
  *          辨识期间保存并恢复用户原始控制模式与指令。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "identify_flux.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include "foc_port.h"

#if ENABLE_IDENTIFY_FLUX

/* Private typedef -----------------------------------------------------------*/
/**
  * @brief 辨识内部状态机步骤
  */
typedef enum
{
    FSTEP_IDLE = 0, /*!< 空闲状态 */
    FSTEP_RAMP_LOW, /*!< 升速到低速目标点 */
    FSTEP_SETTLE_LOW, /*!< 低速点稳态等待 */
    FSTEP_SAMPLE_LOW, /*!< 低速点固定行程采样 */
    FSTEP_RAMP_HIGH, /*!< 升速到高速目标点 */
    FSTEP_SETTLE_HIGH, /*!< 高速点稳态等待 */
    FSTEP_SAMPLE_HIGH, /*!< 高速点固定行程采样 */
    FSTEP_RAMP_STOP, /*!< 降速停止 */
    FSTEP_WAIT_CALC, /*!< 等待主循环离线解算 */
    FSTEP_DONE /*!< 辨识完成 */
} FluxStep_t;

/* Private variables ---------------------------------------------------------*/
/* volatile 标记：中断与主循环共享变量，防止编译器优化导致读写不一致 */
static volatile FluxStep_t step = FSTEP_IDLE; /*!< 当前状态机步骤 */
static volatile CalibStatus_t status = CALIB_IDLE; /*!< 整体辨识状态 */
static volatile uint8_t calc_ready = 0U; /*!< 计算就绪标志（中断置位，主循环清零） */
static volatile uint8_t abort_err = 0U; /*!< 异常终止标志 */

static uint32_t tick, hold_tick, sample_ticks; /*!< 阶段计时、停机保持计时、采样点数计数 */
static float sum_ud, sum_uq, sum_id, sum_iq, sum_cd, sum_cq; /*!< 各物理量累加和 */
static float prev_angle, travel; /*!< 上一帧角度、累计机械行程 */
static uint8_t sample_started; /*!< 采样起始标记 */

static FluxPoint_t pt_low, pt_high; /*!< 低速、高速工作点的稳态数据 */
static float result_flux = 0.0f; /*!< 最终辨识得到的磁链 */

static CtrlMode_t saved_mode = CTRL_MODE_OPENLOOP; /*!< 保存用户原始控制模式 */
static float saved_target_vel = 0.0f; /*!< 保存用户原始转速指令 */
static float saved_target_id = 0.0f; /*!< 保存用户原始 d 轴电流指令 */
static uint8_t state_saved = 0U; /*!< 状态已保存标志 */

/* Private function prototypes -----------------------------------------------*/
static void ResetAccum(void);
static void RestoreUserCmd(Motor_t *m);
static void EnterRampStop(Motor_t *m, uint8_t is_err);
static bool RampReached(const Motor_t *m, float target_rpm);
static void PhaseDirection(const Motor_t *m, float *alpha, float *beta);

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  重置采样累加器，每个工作点采样前调用。
  * @retval None
  */
static void ResetAccum(void)
{
    sample_ticks = 0U;
    sample_started = 0U;
    travel = 0.0f;
    sum_ud = sum_uq = sum_id = sum_iq = sum_cd = sum_cq = 0.0f;
}

/**
  * @brief  恢复用户原始控制指令与模式，辨识结束/中止时调用。
  * @param  m 电机结构体指针
  * @retval None
  */
static void RestoreUserCmd(Motor_t *m)
{
    if (state_saved != 0U)
    {
        m->mode = saved_mode;
        m->target_vel = saved_target_vel;
        m->target_id = saved_target_id;
        state_saved = 0U;
    }
}

/**
  * @brief  进入降速停止流程。
  * @param  m 电机结构体指针
  * @param  is_err 1=异常终止，0=正常结束
  * @retval None
  */
static void EnterRampStop(Motor_t *m, uint8_t is_err)
{
    abort_err = is_err;
    m->target_id = 0.0f;
    m->target_vel = 0.0f;
    tick = 0U;
    hold_tick = 0U;
    step = FSTEP_RAMP_STOP;
}

/**
  * @brief  判断转速是否达到目标值（指令与反馈同时达标）。
  * @param  m 电机结构体指针（只读）
  * @param  target_rpm 目标转速 (rpm)
  * @retval true  达到目标
  * @retval false 尚未达到
  */
static bool RampReached(const Motor_t *m, float target_rpm)
{
    return (fabsf(m->vel_ref - target_rpm) < 1.0f) &&
           (fabsf(m->speed_rpm - target_rpm) < 0.25f * target_rpm);
}

/**
  * @brief  计算三相电流的单位方向矢量，用于死区压降投影补偿。
  * @param  m 电机结构体指针（只读）
  * @param  alpha 输出：α 轴方向分量
  * @param  beta 输出：β 轴方向分量
  * @retval None
  * @note   死区压降与电流方向强相关，通过电流方向矢量可估计死区电压的空间相位；
  *         支持软阈值带过渡，避免电流过零时方向跳变
  */
static void PhaseDirection(const Motor_t *m, float *alpha, float *beta)
{
    /* 零电流带的倒数，用于软过渡 */
    const float inv_band = (DEADTIME_ZERO_BAND_A > 0.0f) ? (1.0f / DEADTIME_ZERO_BAND_A) : 0.0f;

    /* 计算各相电流的方向符号，带内线性过渡 */
    float sa = (inv_band > 0.0f) ? FOC_Clamp(m->ia * inv_band, -1.0f, 1.0f)
               : (float)((m->ia > 0.0f) - (m->ia < 0.0f));
    float sb = (inv_band > 0.0f) ? FOC_Clamp(m->ib * inv_band, -1.0f, 1.0f)
               : (float)((m->ib > 0.0f) - (m->ib < 0.0f));
    float sc = (inv_band > 0.0f) ? FOC_Clamp(m->ic * inv_band, -1.0f, 1.0f)
               : (float)((m->ic > 0.0f) - (m->ic < 0.0f));

    /* Clark 变换得到 αβ 坐标系下的方向矢量 */
    *alpha = (2.0f / 3.0f) * (sa - 0.5f * (sb + sc));
    *beta = FOC_INV_SQRT3 * (sb - sc);
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  启动磁链辨识：保存用户状态，切入速度闭环并升速至低速点。
  * @param  m 电机结构体指针
  * @retval true  启动成功
  * @retval false 近静止/转速点配置/电机参数校验未通过
  */
bool IdentifyFlux_Start(Motor_t *m)
{
    if (!m)
    {
        return false;
    }

    /* 安全校验：电机必须处于近静止状态 */
    if (!isfinite(m->speed_rpm) || fabsf(m->speed_rpm) > ID_FLUX_STOP_RPM)
    {
        return false;
    }

    /* 参数校验：高低速点配置合法 */
    if (ID_FLUX_RPM_LOW <= 0.0f || ID_FLUX_RPM_HIGH <= ID_FLUX_RPM_LOW ||
        ID_FLUX_RPM_HIGH > ID_FLUX_SPEED_LIMIT_RPM)
    {
        return false;
    }

    /* 电机本体参数校验：电阻、电感必须有效 */
    if (!isfinite(m->rs) || !isfinite(m->ld) || !isfinite(m->lq) ||
        m->rs <= 0.0f || m->ld <= 0.0f || m->lq <= 0.0f)
    {
        return false;
    }

    /* 保存用户原始控制状态，结束后恢复 */
    saved_mode = m->mode;
    saved_target_vel = m->target_vel;
    saved_target_id = m->target_id;
    state_saved = 1U;

    /* 计算 d 轴电流限制，保证不会过压过流 */
    float id_max_v = (m->rs > 1e-3f) ? (0.15f * m->vbus / m->rs) : 0.0f;
    float id_limit = fminf(0.5f * MOTOR_MAX_CURRENT_A, id_max_v);

    /* 设置 d 轴偏置电流（用于死区方向辨识），切换到速度闭环并给定低速点 */
    m->target_id = FOC_Clamp(ID_FLUX_ID_BIAS_A, -id_limit, id_limit);
    m->mode = CTRL_MODE_SPEED;
    m->target_vel = ID_FLUX_RPM_LOW;

    /* 初始化所有状态变量 */
    tick = 0U;
    hold_tick = 0U;
    abort_err = 0U;
    calc_ready = 0U;

    /* 内存屏障：保证所有变量写入完成后再更新状态 */
    status = CALIB_RUNNING;
    FOC_DMB();
    step = FSTEP_RAMP_LOW;

    return true;
}

/**
  * @brief  中止当前磁链辨识，恢复用户状态。
  * @param  m 电机结构体指针
  * @retval None
  */
void IdentifyFlux_Abort(Motor_t *m)
{
    step = FSTEP_IDLE;
    calc_ready = 0U;
    if (status == CALIB_RUNNING)
    {
        status = CALIB_IDLE;
    }
    RestoreUserCmd(m);
}

/**
  * @brief  磁链辨识高速前置处理：维护状态机、更新转速目标。
  * @param  m 电机结构体指针
  * @retval true  辨识进行中
  * @retval false 辨识结束（成功或失败）
  * @note   20kHz 中断调用，位于电流环运算之前
  */
bool IdentifyFlux_PreTick(Motor_t *m)
{
    if (step == FSTEP_DONE || step == FSTEP_IDLE)
    {
        return false;
    }

    /* 超速保护：超过转速上限 10% 则异常终止 */
    if (!isfinite(m->speed_rpm) || fabsf(m->speed_rpm) > 1.10f * ID_FLUX_SPEED_LIMIT_RPM)
    {
        status = CALIB_ERR;
        step = FSTEP_DONE;
        return false;
    }

    switch (step)
    {
        /* ---------- 低速点：升速阶段 ---------- */
        case FSTEP_RAMP_LOW:
            m->target_vel = ID_FLUX_RPM_LOW;
            if (RampReached(m, ID_FLUX_RPM_LOW))
            {
                tick = 0U;
                step = FSTEP_SETTLE_LOW;
            }
            else if (++tick > FLUX_RAMP_TIMEOUT)
            {
                /* 升速超时，异常终止 */
                EnterRampStop(m, 1U);
            }
            break;

        /* ---------- 低速点：稳态等待阶段 ---------- */
        case FSTEP_SETTLE_LOW:
            m->target_vel = ID_FLUX_RPM_LOW;
            if (++tick >= FLUX_SETTLE_TICKS)
            {
                /* 重置采样累加器，进入采样 */
                ResetAccum();
                step = FSTEP_SAMPLE_LOW;
            }
            break;

        /* ---------- 低速点：采样阶段 ---------- */
        case FSTEP_SAMPLE_LOW:
            m->target_vel = ID_FLUX_RPM_LOW;
            break;

        /* ---------- 高速点：升速阶段 ---------- */
        case FSTEP_RAMP_HIGH:
            m->target_vel = ID_FLUX_RPM_HIGH;
            if (RampReached(m, ID_FLUX_RPM_HIGH))
            {
                tick = 0U;
                step = FSTEP_SETTLE_HIGH;
            }
            else if (++tick > FLUX_RAMP_TIMEOUT)
            {
                EnterRampStop(m, 1U);
            }
            break;

        /* ---------- 高速点：稳态等待阶段 ---------- */
        case FSTEP_SETTLE_HIGH:
            m->target_vel = ID_FLUX_RPM_HIGH;
            if (++tick >= FLUX_SETTLE_TICKS)
            {
                ResetAccum();
                step = FSTEP_SAMPLE_HIGH;
            }
            break;

        /* ---------- 高速点：采样阶段 ---------- */
        case FSTEP_SAMPLE_HIGH:
            m->target_vel = ID_FLUX_RPM_HIGH;
            break;

        /* ---------- 降速停止阶段 ---------- */
        case FSTEP_RAMP_STOP:
            m->target_vel = 0.0f;

            /* 降速超时保护 */
            if (++tick >= FLUX_RAMP_TIMEOUT)
            {
                status = CALIB_ERR;
                step = FSTEP_DONE;
                return false;
            }

            /* 转速降到阈值以下，保持一段时间后进入计算 */
            if (fabsf(m->vel_ref) < 1.0f && fabsf(m->speed_rpm) < ID_FLUX_STOP_RPM)
            {
                if (++hold_tick >= FLUX_STOP_HOLD_TICKS)
                {
                    /* 置位计算就绪，通知主循环解算 */
                    step = FSTEP_WAIT_CALC;
                    FOC_DMB();
                    calc_ready = 1U;
                }
            }
            else
            {
                /* 转速波动，重置保持计时 */
                hold_tick = 0U;
            }
            break;

        /* ---------- 等待计算阶段 ---------- */
        case FSTEP_WAIT_CALC:
            m->target_vel = 0.0f;
            m->target_id = 0.0f;
            break;

        default:
            return false;
    }

    return true;
}

/**
  * @brief  磁链辨识高速后置采样：按机械行程加权累加稳态数据。
  * @param  m 电机结构体指针
  * @param  sin_t 当前电角度正弦值
  * @param  cos_t 当前电角度余弦值
  * @retval None
  * @note   20kHz 中断调用，位于电流环计算完成、死区补偿之后
  */
void IdentifyFlux_PostTick(Motor_t *m, float sin_t, float cos_t)
{
    /* 仅在两个采样阶段执行累加 */
    if (step != FSTEP_SAMPLE_LOW && step != FSTEP_SAMPLE_HIGH)
    {
        return;
    }

    /* 电压饱和防护：与 SVPWM 调制极限对齐并预留 5% 裕度。
       PWM 饱和后实际电压不等于指令电压，电压方程完全失真，必须终止 */
    float v_lim_sq = m->modulation.flux_limit_sq;
    float u_sq = m->u_alpha * m->u_alpha + m->u_beta * m->u_beta;
    if (!isfinite(u_sq) || !isfinite(v_lim_sq) || v_lim_sq <= 0.0f || u_sq >= v_lim_sq)
    {
        EnterRampStop(m, 1U);
        return;
    }

    /* 首拍初始化角度基准，不参与累加 */
    float angle = m->mech_angle;
    if (!sample_started)
    {
        prev_angle = angle;
        sample_started = 1U;
        return;
    }

    /* 计算单步机械角度差（自动处理跨圈），最后一拍按剩余行程加权，保证总行程精准 */
    float delta = FOC_WrapPi(angle - prev_angle);
    prev_angle = angle;
    float remaining = FLUX_SAMPLE_TRAVEL_RAD - travel;
    bool done = (delta >= remaining);
    float weight = done ? (remaining / delta) : 1.0f;

    /* 计算电流方向矢量并变换到 dq 轴，用于死区压降补偿 */
    float ca, cb, cd, cq;
    PhaseDirection(m, &ca, &cb);
    FOC_Park(ca, cb, sin_t, cos_t, &cd, &cq);

    /* 按权重累加各物理量 */
    sum_ud += weight * m->ud;
    sum_uq += weight * m->uq;
    sum_id += weight * m->id;
    sum_iq += weight * m->iq;
    sum_cd += weight * cd;
    sum_cq += weight * cq;

    /* 未采满则累计行程，继续采样 */
    if (!done)
    {
        travel += delta;
        /* 采样超时保护 */
        if (++sample_ticks >= FLUX_RAMP_TIMEOUT)
        {
            EnterRampStop(m, 1U);
        }
        return;
    }

    /* 采满 2 个机械圈：计算本工作点的所有稳态平均值 */
    float intervals = (float)sample_ticks + weight;
    float inv_count = 1.0f / intervals;
    FluxPoint_t *pt = (step == FSTEP_SAMPLE_LOW) ? &pt_low : &pt_high;

    pt->ud_avg = sum_ud * inv_count;
    pt->uq_avg = sum_uq * inv_count;
    pt->id_avg = sum_id * inv_count;
    pt->iq_avg = sum_iq * inv_count;
    pt->cd_avg = sum_cd * inv_count;
    pt->cq_avg = sum_cq * inv_count;
    pt->sample_sec = intervals / PWM_FREQ_HZ;

    /* 固定行程计算平均电角速度，比瞬时测速更准确平稳 */
    pt->we_avg = (float)MOTOR_POLE_PAIRS * FLUX_SAMPLE_TRAVEL_RAD / pt->sample_sec;

    if (step == FSTEP_SAMPLE_LOW)
    {
        /* 低速点完成，切换到高速点升速 */
        tick = 0U;
        m->target_vel = ID_FLUX_RPM_HIGH;
        step = FSTEP_RAMP_HIGH;
    }
    else
    {
        /* 高速点完成，进入降速停止流程 */
        EnterRampStop(m, 0U);
    }
}

/**
  * @brief  磁链离线解算：双速差分 + 死区残余压降补偿。
  * @param  m 电机结构体指针
  * @retval None
  * @note   主循环调用，大计算量浮点运算在此执行，不占用中断时间；
  *         解算在开中断状态完成，结果关中断原子提交，防止与急停/中止竞态
  */
void IdentifyFlux_Process(Motor_t *m)
{
    if (!m || m->state != MOTOR_STATE_CALIB || calc_ready == 0U)
    {
        return;
    }
    FOC_DMB();

    bool ok = false;
    float psi = 0.0f;

    /* 无异常终止才执行计算 */
    if (abort_err == 0U)
    {
        /* 两点电角速度差：转速差足够大，保证差分信噪比 */
        float d_we = pt_high.we_avg - pt_low.we_avg;
        if (d_we > 30.0f)
        {
            /* d 轴反电动势差分：ΔEd = ΔUd - Rs·ΔId + Lq·Δ(ω·Iq) */
            float d_ed = (pt_high.ud_avg - pt_low.ud_avg)
                       - m->rs * (pt_high.id_avg - pt_low.id_avg)
                       + m->lq * (pt_high.we_avg * pt_high.iq_avg - pt_low.we_avg * pt_low.iq_avg);

            /* 死区残余压降补偿：死区压降是与电流方向相关的固定误差，
               通过零速外推得到残余死区电压，再按电流方向投影到 q 轴扣除 */
            float ud_net_low = pt_low.ud_avg + m->lq * pt_low.we_avg * pt_low.iq_avg;
            float ud_net_high = pt_high.ud_avg + m->lq * pt_high.we_avg * pt_high.iq_avg;

            /* 零速外推：角速度为 0 时的 d 轴电压即为残余死区压降 */
            float ud_zero = (pt_high.we_avg * ud_net_low - pt_low.we_avg * ud_net_high) / d_we;
            float v_dt_rem = ud_zero - m->rs * 0.5f * (pt_low.id_avg + pt_high.id_avg);

            float cd_avg = 0.5f * (pt_low.cd_avg + pt_high.cd_avg);
            float d_vdt_q = 0.0f;

            /* 电流方向有效时，计算 q 轴方向的死区压降差分项 */
            if (fabsf(pt_low.id_avg) > 0.3f && fabsf(pt_high.id_avg) > 0.3f &&
                fabsf(cd_avg) > 0.3f && fabsf(v_dt_rem) < 1.0f)
            {
                d_vdt_q = (v_dt_rem / cd_avg) * (pt_high.cq_avg - pt_low.cq_avg);
            }

            /* q 轴反电动势差分：ΔEq = ΔUq - Rs·ΔIq - Ld·Δ(ω·Id) - 死区压降差 */
            float d_eq = (pt_high.uq_avg - pt_low.uq_avg)
                       - m->rs * (pt_high.iq_avg - pt_low.iq_avg)
                       - m->ld * (pt_high.we_avg * pt_high.id_avg - pt_low.we_avg * pt_low.id_avg)
                       - d_vdt_q;

            if (d_eq > 0.0f)
            {
                /* 反电动势矢量模长 ÷ 角速度差 = 永磁磁链幅值 */
                psi = sqrtf(d_ed * d_ed + d_eq * d_eq) / d_we;

                /* 磁链范围合理性校验 */
                if (isfinite(psi) && psi >= ID_FLUX_MIN_WB && psi <= ID_FLUX_MAX_WB)
                {
                    ok = true;
                }
            }
        }
    }

    /* 关中断原子提交结果，防止解算期间被急停/中止抢占后盲写磁链与状态 */
    uint32_t crit = FOC_CritEnter();
    if (m->state == MOTOR_STATE_CALIB && step == FSTEP_WAIT_CALC && calc_ready != 0U)
    {
        if (ok)
        {
            result_flux = psi;
            m->flux_linkage = psi;
        }

        /* 下一拍 PreTick 返回 false，由 motor 层统一关管并恢复用户指令 */
        calc_ready = 0U;
        status = ok ? CALIB_OK : CALIB_ERR;
        FOC_DMB();
        step = FSTEP_DONE;
    }
    FOC_CritExit(crit);
}

/**
  * @brief  获取当前磁链辨识状态。
  * @retval 校准状态（空闲/运行中/成功/失败）
  */
CalibStatus_t IdentifyFlux_GetStatus(void)
{
    return status;
}

/**
  * @brief  获取磁链辨识结果。
  * @retval 永磁磁链幅值 (Wb)
  */
float IdentifyFlux_GetResult(void)
{
    return result_flux;
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：启动辨识直接返回失败。
  */
bool IdentifyFlux_Start(Motor_t *m)
{
    (void)m;
    return false;
}

/**
  * @brief 功能禁用：中止辨识为空操作。
  */
void IdentifyFlux_Abort(Motor_t *m)
{
    (void)m;
}

/**
  * @brief 功能禁用：前置步进直接返回结束。
  */
bool IdentifyFlux_PreTick(Motor_t *m)
{
    (void)m;
    return false;
}

/**
  * @brief 功能禁用：后置采样为空操作。
  */
void IdentifyFlux_PostTick(Motor_t *m, float sin_t, float cos_t)
{
    (void)m;
    (void)sin_t;
    (void)cos_t;
}

/**
  * @brief 功能禁用：离线解算为空操作。
  */
void IdentifyFlux_Process(Motor_t *m)
{
    (void)m;
}

/**
  * @brief 功能禁用：状态恒为空闲。
  */
CalibStatus_t IdentifyFlux_GetStatus(void)
{
    return CALIB_IDLE;
}

/**
  * @brief 功能禁用：结果恒为零。
  */
float IdentifyFlux_GetResult(void)
{
    return 0.0f;
}

#endif /* ENABLE_IDENTIFY_FLUX */