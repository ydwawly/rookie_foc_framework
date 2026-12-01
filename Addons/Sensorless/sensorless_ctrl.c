/**
  ******************************************************************************
  * @file    sensorless_ctrl.c
  * @brief   真无感闭环控制插件实现（基于统一观测调度层 Obs_GetActive() 输出）。
  *          流程：PRE_KICK(90°, 80ms) → ALIGN(0°, 220ms) → IF_RAMP(d轴恒流+q轴主动阻尼)
  *                → 四重锁相达标后完整投影切入 SL_CLOSED → 1kHz 独立 PI（200ms 退坡阻尼）。
  * @note    失步保护：I/F 超时 1.5s 未锁相，或闭环期观测信号失效 / 反转 / 低于 20rpm
  *          持续 150ms，返回 false 交由 Motor 层触发 FAULT_SENSORLESS_STALL 急停。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "sensorless_ctrl.h"
#include "motor_config.h"
#include "obs_sensorless.h"
#include "foc_math.h"
#include "foc_port.h"
#include <math.h>
#include <string.h>

/* Exported variables --------------------------------------------------------*/
SensorlessCtrl_t sensorless;

#if ENABLE_SENSORLESS && (OBS_ACTIVE_TYPE != OBS_TYPE_NONE)

/* Private define ------------------------------------------------------------*/
#define SL_RPM_TO_OMEGA_E ((FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS) /*!< 机械转速 (rpm) → 电角速度 (rad/s) */
#define SL_RAD_TO_DEG (180.0f / FOC_PI) /*!< 弧度 → 角度换算系数 */
#define SL_DEG_TO_RAD (FOC_PI / 180.0f) /*!< 角度 → 弧度换算系数 */

/* I/F 主动阻尼与四重切入门限常量（已通过 12/12 封版验收） */
#define SL_IF_TARGET_RPM (SL_HANDOFF_RPM + 28.0f) /*!< I/F 最终拖动转速 (103 rpm) */
#define SL_IF_DAMP_MIN_RPM 35.0f /*!< 启用 I/F q 轴主动阻尼的最低拖动转速 (rpm) */
#define SL_IF_DAMP_KP 0.0045f /*!< I/F 主动阻尼比例增益 (A/rpm) */
#define SL_IF_DAMP_MAX_A 0.30f /*!< I/F 主动阻尼电流限幅 (A) */
#define SL_LOCK_SPD_MIN_RPM 72.0f /*!< 切入观测转速下限 (rpm) */
#define SL_LOCK_SPD_MAX_RPM 125.0f /*!< 切入观测转速上限 (rpm) */
#define SL_LOCK_ANG_MIN_DEG (-5.0f) /*!< 切入功角下限 (°)，兼容阻尼平顺后的小功角 */
#define SL_LOCK_ANG_MAX_DEG 65.0f /*!< 切入功角上限 (°) */

/* 切入无扰衔接与 200ms 过渡阻尼常量 */
#define SL_HANDOFF_KP_SCALE 1.4f /*!< 切入瞬间速度环比例增益倍率 */
#define SL_HANDOFF_IQ_INT_A 0.20f /*!< 切入瞬间速度环积分预装幅值 (A) */
#define SL_HANDOFF_DAMP_TICKS 4000U /*!< 比例增益退回标称值的过渡时长：200ms (20kHz tick) */

/* Exported functions --------------------------------------------------------*/

void Sensorless_Init(void)
{
    memset(&sensorless, 0, sizeof(sensorless));
    PID_Init(&sensorless.pid_speed, SL_SPEED_KP, SL_SPEED_KI, MOTOR_MAX_CURRENT_A);
    sensorless.state = SL_STATE_IDLE;
}

void Sensorless_Reset(void)
{
    sensorless.state = SL_STATE_IDLE;
    sensorless.dir = 1.0f;
    sensorless.if_rpm = 0.0f;
    sensorless.if_theta = 0.0f;
    sensorless.id_cmd = 0.0f;
    sensorless.handoff_angle_deg = 0.0f;
    sensorless.tick = 0U;
    sensorless.lock_ticks = 0U;
    sensorless.stall_ticks = 0U;
    sensorless.pid_speed.kp = SL_SPEED_KP;
    PID_Reset(&sensorless.pid_speed);
}

bool Sensorless_Start(Motor_t *m)
{
    if (!m)
    {
        return false;
    }

    Sensorless_Reset();

    sensorless.dir = (m->target_vel < 0.0f) ? -1.0f : 1.0f;
    if (fabsf(m->target_vel) < SL_MIN_SPEED_RPM)
    {
        m->target_vel = sensorless.dir * SL_MIN_SPEED_RPM;
    }

    m->vel_ref = 0.0f;
    m->target_id = 0.0f;
    m->target_iq = 0.0f;
    sensorless.state = SL_STATE_PRE_KICK;

    return true;
}

bool Sensorless_IsClosedLoop(void)
{
    return (sensorless.state == SL_STATE_CLOSED);
}

/**
  * @brief  20kHz 无感快环步进：输出换相电角度、更新 m->target_id/iq 并执行失步监护。
  */
bool Sensorless_FastTick(Motor_t *m, float i_alpha, float i_beta, float *out_elec_angle)
{
    switch (sensorless.state)
    {
        /* ---------- 阶段 0：90° 预牵引（80ms），破除 180° 不稳定死点 ---------- */
        case SL_STATE_PRE_KICK:
        {
            sensorless.tick++;
            float ramp = fminf(1.0f, (float)sensorless.tick / (float)SL_PRE_KICK_RAMP_TICKS);
            sensorless.id_cmd = SL_IF_CURRENT_A * ramp;

            *out_elec_angle = FOC_HALF_PI;
            m->target_id = sensorless.id_cmd;
            m->target_iq = 0.0f;

            if (sensorless.tick >= SL_PRE_KICK_TICKS)
            {
                sensorless.tick = 0U;
                sensorless.state = SL_STATE_ALIGN;
            }
            return true;
        }

        /* ---------- 阶段 1：0° 吸合对齐（220ms），结束后预设观测器初值 ---------- */
        case SL_STATE_ALIGN:
        {
            sensorless.tick++;
            sensorless.id_cmd = SL_IF_CURRENT_A;

            *out_elec_angle = 0.0f;
            m->target_id = sensorless.id_cmd;
            m->target_iq = 0.0f;

            if (sensorless.tick >= SL_ALIGN_TICKS)
            {
                sensorless.tick = 0U;
                sensorless.lock_ticks = 0U;
                sensorless.if_rpm = 0.0f;
                sensorless.if_theta = 0.0f;

                Obs_Preset(0.0f, i_alpha, i_beta);
                sensorless.state = SL_STATE_IF_RAMP;
            }
            return true;
        }

        /* ---------- 阶段 2：I/F 主动阻尼强拖加速 + 四重锁相判据 + 无扰切闭环 ---------- */
        case SL_STATE_IF_RAMP:
        {
            if (++sensorless.tick > SL_IF_TIMEOUT_TICKS)
            {
                return false;
            }

            float target_if = sensorless.dir * SL_IF_TARGET_RPM;
            sensorless.if_rpm = FOC_RampTo(sensorless.if_rpm, target_if, SL_IF_ACCEL_RPM_S * FAST_LOOP_DT);
            sensorless.if_theta = FOC_WrapAngle(sensorless.if_theta + sensorless.if_rpm * SL_RPM_TO_OMEGA_E * FAST_LOOP_DT);
            sensorless.id_cmd = SL_IF_CURRENT_A;
            m->vel_ref = sensorless.if_rpm;

            const ObsOut_t *out = Obs_GetActive();
            const float est_rpm = out->speed_rpm;
            float delta_theta = FOC_WrapPi(sensorless.if_theta - out->theta);

            /* I/F 主动阻尼：在 if_theta 坐标系 q 轴注入速度差阻尼电流，压平磁弹簧振荡 */
            float iq_damp = 0.0f;
            if (out->handoff_ok && fabsf(sensorless.if_rpm) >= SL_IF_DAMP_MIN_RPM)
            {
                iq_damp = FOC_Clamp(SL_IF_DAMP_KP * (sensorless.if_rpm - est_rpm),
                                    -SL_IF_DAMP_MAX_A, SL_IF_DAMP_MAX_A);
            }

            /* 四重锁相判据：最短时长 + 转速窗 + 观测信号健康 + 功角窗 */
            const bool time_ok = (sensorless.tick >= SL_IF_MIN_TICKS);
            const bool spd_ok = ((est_rpm * sensorless.dir) >= SL_LOCK_SPD_MIN_RPM) &&
                                ((est_rpm * sensorless.dir) <= SL_LOCK_SPD_MAX_RPM) &&
                                (fabsf(sensorless.if_rpm) >= SL_HANDOFF_RPM);
            const bool sig_ok = out->handoff_ok;
            const bool ang_ok = ((delta_theta * sensorless.dir) > (SL_LOCK_ANG_MIN_DEG * SL_DEG_TO_RAD)) &&
                                ((delta_theta * sensorless.dir) < (SL_LOCK_ANG_MAX_DEG * SL_DEG_TO_RAD));

            if (time_ok && spd_ok && sig_ok && ang_ok)
            {
                sensorless.lock_ticks++;
            }
            else
            {
                sensorless.lock_ticks = 0U;
            }

            /* 连续达标 SL_LOCK_CONFIRM_TICKS（6ms）：切入真无感闭环 */
            if (sensorless.lock_ticks >= SL_LOCK_CONFIRM_TICKS)
            {
                float sin_d, cos_d;
                FOC_SinCos(FOC_WrapAngle(delta_theta), &sin_d, &cos_d);

                /* 把 (I_if, iq_damp) 从 if_theta 坐标系投影到观测 d 轴，保电流矢量连续 */
                float id_handoff = SL_IF_CURRENT_A * cos_d - iq_damp * sin_d;

                sensorless.handoff_angle_deg = delta_theta * SL_RAD_TO_DEG;
                sensorless.id_cmd = id_handoff;
                sensorless.tick = 0U;
                sensorless.stall_ticks = 0U;

                const float cmd_mag = FOC_Clamp(fabsf(m->target_vel), SL_MIN_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
                const float ref_mag = fminf(cmd_mag, fabsf(sensorless.if_rpm));
                m->vel_ref = sensorless.dir * ref_mag;

                /* 速度环按 1.4 倍过渡增益 + 0.20A 积分预装，首拍无扰衔接 */
                const float kp_handoff = SL_HANDOFF_KP_SCALE * SL_SPEED_KP;
                const float iq_int = sensorless.dir * SL_HANDOFF_IQ_INT_A;
                const float iq_init = FOC_Clamp(iq_int + kp_handoff * (m->vel_ref - est_rpm),
                                                -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
                sensorless.pid_speed.kp = kp_handoff;
                sensorless.pid_speed.integral = iq_int;
                sensorless.pid_speed.output = iq_init;

                /* 电流环积分对齐为纯欧姆压降，消除死区与反电势前馈首拍叠加冲击 */
                m->pid_id.integral = FOC_Clamp(m->rs * id_handoff, -m->pid_id.out_limit, m->pid_id.out_limit);
                m->pid_iq.integral = FOC_Clamp(m->rs * iq_init, -m->pid_iq.out_limit, m->pid_iq.out_limit);

                m->target_id = id_handoff;
                m->target_iq = iq_init;
                sensorless.state = SL_STATE_CLOSED;

                *out_elec_angle = out->theta;
                return true;
            }

            *out_elec_angle = sensorless.if_theta;
            m->target_id = sensorless.id_cmd;
            m->target_iq = iq_damp;
            return true;
        }

        /* ---------- 阶段 3：真无感闭环运行 + d 轴偏置淡出 + 失步监护 ---------- */
        case SL_STATE_CLOSED:
        {
            if (sensorless.tick < UINT32_MAX)
            {
                sensorless.tick++;
            }

            /* d 轴电流按 SL_ID_DECAY_TICKS（30ms）速率平滑过渡：低速保持偏置，高速线性归零 */
            const float fade_span_rpm = SL_CLOSED_ID_FADE_END_RPM - SL_CLOSED_ID_FADE_START_RPM;
            const float id_weight = FOC_Clamp((SL_CLOSED_ID_FADE_END_RPM - fabsf(m->vel_ref)) / fade_span_rpm,
                                              0.0f, 1.0f);
            const float id_target = SL_CLOSED_ID_BIAS_A * id_weight;
            const float id_step = SL_IF_CURRENT_A / (float)SL_ID_DECAY_TICKS;
            sensorless.id_cmd = FOC_RampTo(sensorless.id_cmd, id_target, id_step);
            m->target_id = sensorless.id_cmd;

            const ObsOut_t *out = Obs_GetActive();
            bool sig_lost = !out->signal_ok;
            bool spd_lost = ((out->speed_rpm * sensorless.dir) < SL_STALL_MIN_RPM);

            if (sig_lost || spd_lost)
            {
                if (++sensorless.stall_ticks >= SL_STALL_CONFIRM_TICKS)
                {
                    return false;
                }
            }
            else
            {
                sensorless.stall_ticks = 0U;
            }

            *out_elec_angle = out->theta;
            return true;
        }

        default:
            return false;
    }
}

/**
  * @brief  1kHz 无感慢环速度控制：闭环态执行独立 PI，前 200ms 比例增益平滑退坡。
  */
void Sensorless_SlowTick(Motor_t *m)
{
    if (sensorless.state != SL_STATE_CLOSED)
    {
        return;
    }

    float cmd_mag = FOC_Clamp(fabsf(m->target_vel), SL_MIN_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
    float vel_cmd = sensorless.dir * cmd_mag;
    m->vel_ref = FOC_RampTo(m->vel_ref, vel_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);

    const float fb_rpm = Obs_GetActive()->speed_rpm;
    const uint32_t closed_ticks = sensorless.tick;
    const float kp_scale = (closed_ticks < SL_HANDOFF_DAMP_TICKS)
                           ? (1.0f + (SL_HANDOFF_KP_SCALE - 1.0f) *
                              (float)(SL_HANDOFF_DAMP_TICKS - closed_ticks) / (float)SL_HANDOFF_DAMP_TICKS)
                           : 1.0f;
    sensorless.pid_speed.kp = SL_SPEED_KP * kp_scale;
    float iq_ref = PID_Step(&sensorless.pid_speed, m->vel_ref - fb_rpm, SLOW_LOOP_DT);

    uint32_t crit = FOC_CritEnter();
    if (m->state == MOTOR_STATE_RUN && m->mode == CTRL_MODE_SENSORLESS &&
        sensorless.state == SL_STATE_CLOSED)
    {
        m->target_iq = iq_ref;
    }
    FOC_CritExit(crit);
}

#else

/* Exported functions (功能禁用时的零开销空桩) --------------------------------*/
void Sensorless_Init(void)
{
    memset(&sensorless, 0, sizeof(sensorless));
}

void Sensorless_Reset(void)
{
    sensorless.state = SL_STATE_IDLE;
}

bool Sensorless_Start(Motor_t *m)
{
    (void)m;
    return false;
}

bool Sensorless_IsClosedLoop(void)
{
    return false;
}

bool Sensorless_FastTick(Motor_t *m, float i_alpha, float i_beta, float *out_elec_angle)
{
    (void)m;
    (void)i_alpha;
    (void)i_beta;
    *out_elec_angle = 0.0f;
    return false;
}

void Sensorless_SlowTick(Motor_t *m)
{
    (void)m;
}

#endif /* ENABLE_SENSORLESS && (OBS_ACTIVE_TYPE != OBS_TYPE_NONE) */