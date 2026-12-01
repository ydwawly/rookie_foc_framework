/**
  ******************************************************************************
  * @file    motor.c
  * @brief   电机控制核心模块实现（经典双节拍 FOC 主线）。
  *           + 20kHz 快环：采样 → 过流保护 → Clarke/Park → 电流 PI → 反Park → SVPWM
  *           + 1kHz  慢环：测速 → 慢速保护 → 位置环 → 速度环
  * @note    所有插件（解耦、死区、无感、校准）关闭时均自动退化为空桩，
  *          新手可从 Motor_FastLoop_20kHz 与 Motor_SlowLoop_1kHz 直接看懂完整 FOC。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "foc_port.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "comp_deadtime.h"
#include "comp_motor.h"
#include "ctrl_current.h"
#include "motor_calib.h"
#include "obs_sensorless.h"
#include "sensorless_ctrl.h"
#include <math.h>
#include <string.h>

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  刷新母线电压与 SVPWM 调制缓存（除法在临界区外完成）。
  */
static void Motor_UpdateVbus(Motor_t *m)
{
    float vbus = Bsp_ADC_GetVbus();
    FOC_Modulation_t mod = FOC_ModulationInit(vbus, PWM_DUTY_MAX - 0.5f);

    uint32_t crit = FOC_CritEnter();
    m->vbus = vbus;
    m->modulation = mod;
    FOC_CritExit(crit);
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  按极点配置法自动计算电流环 PI 参数：Kp = ωc·L，Ki = ωc·R。
  */
void Motor_UpdateCurrentPI(Motor_t *m)
{
    float wc = FOC_TWO_PI * CURRENT_LOOP_BW_HZ;
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, PWM_DUTY_MAX - 0.5f);

    PID_Init(&m->pid_id, wc * m->ld, wc * m->rs, u_lim);
    PID_Init(&m->pid_iq, wc * m->lq, wc * m->rs, u_lim);
}

/**
  * @brief  复位所有控制器与插件状态，消除历史积分残留。
  */
void Motor_ResetControllers(Motor_t *m)
{
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, PWM_DUTY_MAX - 0.5f);

    m->pid_id.out_limit = u_lim;
    m->pid_iq.out_limit = u_lim;

    PID_Reset(&m->pid_id);
    PID_Reset(&m->pid_iq);
    PID_Reset(&m->pid_speed);
#if ENABLE_SPEED_LADRC
    LADRC_Reset(&m->ladrc_speed, 0.0f);
#endif
    PID_Reset(&m->pid_pos);

    CompMotor_Reset();
    CompDeadtime_Reset();
    Protect_Reset();
    Obs_Reset(m);
    Sensorless_Reset();

    m->vel_ref = 0.0f;
    m->ud = m->uq = 0.0f;
    m->u_alpha = m->u_beta = 0.0f;
}

/**
  * @brief  电机核心初始化：加载默认本体参数并初始化全部控制环。
  */
void Motor_Init(Motor_t *m)
{
    memset(m, 0, sizeof(*m));

    m->state = MOTOR_STATE_IDLE;
    m->mode = CTRL_MODE_OPENLOOP;

    Motor_UpdateVbus(m);

#if ENABLE_SPEED_LADRC
    LADRC_Init(&m->ladrc_speed, LADRC_SPEED_WC, LADRC_SPEED_WO, LADRC_SPEED_B0, MOTOR_MAX_CURRENT_A, SLOW_LOOP_DT);
#endif

    m->encoder_sign = MOTOR_ENCODER_SIGN;
    m->elec_zero = MOTOR_ELEC_ZERO_RAD;
    m->rs = MOTOR_RS_OHM;
    m->ld = MOTOR_LD_H;
    m->lq = MOTOR_LQ_H;
    m->flux_linkage = MOTOR_FLUX_WB;

    Motor_UpdateCurrentPI(m);
    CompMotor_Init();

    PID_Init(&m->pid_speed, SPEED_LOOP_KP, SPEED_LOOP_KI, MOTOR_MAX_CURRENT_A);
    PID_Init(&m->pid_pos, POS_LOOP_KP, 0.0f, POS_MAX_SPEED_RPM);

    Protect_Reset();
    Obs_Init(m);
    Sensorless_Init();
    Bsp_PWM_Disable();
}

/**
  * @brief  使能电机并切入指定控制模式（关中断原子切换）。
  */
bool Motor_Enable(Motor_t *m, CtrlMode_t mode)
{
    if (!m || m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        return false;
    }

    Motor_UpdateVbus(m);
    if (!isfinite(m->vbus) || m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
    {
        return false;
    }

    if (mode != CTRL_MODE_OPENLOOP && mode != CTRL_MODE_SENSORLESS &&
        Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
    {
        return false;
    }

    Obs_SyncParams(m);

    uint32_t crit = FOC_CritEnter();

    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        FOC_CritExit(crit);
        return false;
    }

    Motor_ResetControllers(m);

    m->vel_ref = m->speed_rpm;
    m->target_id = 0.0f;

#if ENABLE_SPEED_LADRC
    LADRC_Reset(&m->ladrc_speed, m->speed_rpm);
#endif

    if (mode == CTRL_MODE_POSITION)
    {
        m->target_pos = m->total_pos;
    }

    if (mode == CTRL_MODE_SPEED || mode == CTRL_MODE_POSITION)
    {
        m->target_iq = 0.0f;
    }

    if (mode == CTRL_MODE_SENSORLESS && !Sensorless_Start(m))
    {
        FOC_CritExit(crit);
        return false;
    }

    m->mode = mode;
    m->state = MOTOR_STATE_RUN;
    Bsp_PWM_Enable();

    FOC_CritExit(crit);
    return true;
}

/**
  * @brief  正常停机：关断 PWM，复位控制器，回到空闲状态。
  */
void Motor_Disable(Motor_t *m)
{
    uint32_t crit = FOC_CritEnter();

    Bsp_PWM_Disable();
    Motor_ResetControllers(m);
    m->target_id = 0.0f;
    m->target_iq = 0.0f;
    m->duty_a = m->duty_b = m->duty_c = 0.5f;
    MotorCalib_Abort(m);

    if (m->state != MOTOR_STATE_FAULT)
    {
        m->state = MOTOR_STATE_IDLE;
    }

    FOC_CritExit(crit);
}

/**
  * @brief  紧急停机：立即关断 PWM 并锁存故障状态。
  */
void Motor_EmergencyStop(Motor_t *m)
{
    uint32_t crit = FOC_CritEnter();

    Bsp_PWM_Disable();
    m->state = MOTOR_STATE_FAULT;
    MotorCalib_Abort(m);
    m->target_id = 0.0f;
    m->target_iq = 0.0f;

    FOC_CritExit(crit);
}

/**
  * @brief  清除故障锁存（仅在母线电压恢复正常后允许清除）。
  */
bool Motor_ClearFault(Motor_t *m)
{
    if (m->state != MOTOR_STATE_FAULT)
    {
        return true;
    }

    Motor_UpdateVbus(m);
    if (!isfinite(m->vbus) || m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
    {
        return false;
    }

    uint32_t crit = FOC_CritEnter();

    Bsp_PWM_Disable();
    m->fault_code = FAULT_NONE;
    m->state = MOTOR_STATE_IDLE;
    Protect_Reset();

    FOC_CritExit(crit);
    return true;
}

/**
  * @brief  启动参数校准或辨识任务。
  */
bool Motor_StartCalib(Motor_t *m, CalibTask_t task)
{
    if (!m || task == CALIB_NONE || m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        return false;
    }

    Motor_UpdateVbus(m);
    if (!isfinite(m->vbus) || m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
    {
        return false;
    }
    if (Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
    {
        return false;
    }

    uint32_t crit = FOC_CritEnter();

    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        FOC_CritExit(crit);
        return false;
    }

    Motor_ResetControllers(m);
    m->target_iq = 0.0f;

    if (!MotorCalib_Start(m, task))
    {
        FOC_CritExit(crit);
        return false;
    }

    m->state = MOTOR_STATE_CALIB;
    Bsp_PWM_Enable();

    FOC_CritExit(crit);
    return true;
}

/**
  * @brief  校准主循环处理（大计算量解算在主循环执行）。
  */
void Motor_ProcessCalibration(Motor_t *m)
{
    MotorCalib_Process(m);
}

/**
  * @brief  20kHz 高速电流环主线（由 ADC2 注入完成中断驱动）。
  *         8 步直白流程：采样 → 保护 → 校准分支 → Clarke → 换相角 → Park → 电流PI → 反Park+SVPWM。
  */
void Motor_FastLoop_20kHz(Motor_t *m)
{
    /* 1. 读三相电流与编码器机械角 */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    float raw_angle = Bsp_Encoder_GetAngleRad();
    m->mech_angle = CompMotor_LinearizeAngle(FOC_WrapAngle((float)m->encoder_sign * raw_angle));

    /* 2. 快速过流保护：瞬时超限立即急停 */
    if (Protect_CheckFast(m))
    {
        Motor_EmergencyStop(m);
        return;
    }

    /* 3. 校准分支（非校准态直接跳过） */
    bool calib_closed = (m->state == MOTOR_STATE_CALIB) && MotorCalib_UsesClosedLoop();
    if (m->state == MOTOR_STATE_CALIB && !calib_closed)
    {
        if (MotorCalib_FastVoltageTick(m, raw_angle, &m->u_alpha, &m->u_beta))
        {
            (void)FOC_SVPWM(m->u_alpha, m->u_beta, &m->modulation, &m->duty_a, &m->duty_b, &m->duty_c);
            Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c);
        }
        else
        {
            Motor_Disable(m);
            m->pos_inited = false;
            m->speed_rpm = 0.0f;
        }
        return;
    }

    if (m->state != MOTOR_STATE_RUN && !calib_closed)
    {
        return;
    }

    if (calib_closed && !MotorCalib_FastPreTick(m))
    {
        Motor_Disable(m);
        return;
    }

    /* 4. Clarke 变换（ABC → αβ）+ 刷新无感观测器（关闭时为空桩） */
    float i_alpha, i_beta;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);
    Obs_Update(m, i_alpha, i_beta);

    /* 5. 获取本拍换相电角度 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        float omega_e = m->openloop_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
        m->elec_angle = FOC_WrapAngle(m->elec_angle + omega_e * FAST_LOOP_DT);
    }
    else if (m->mode == CTRL_MODE_SENSORLESS)
    {
        if (!Sensorless_FastTick(m, i_alpha, i_beta, &m->elec_angle))
        {
            m->fault_code |= FAULT_SENSORLESS_STALL;
            Motor_EmergencyStop(m);
            return;
        }
    }
    else
    {
        m->elec_angle = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    }

    /* 6. Park 变换（αβ → dq） */
    float sin_t, cos_t;
    FOC_SinCos(m->elec_angle, &sin_t, &cos_t);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &m->id, &m->iq);

    /* 7. 电流环 PI（+ 可选前馈解耦）生成 dq 电压 */
    float id_ref = 0.0f;
    float iq_ref = 0.0f;
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        m->ud = 0.0f;
        m->uq = FOC_Clamp(m->openloop_uq, -MOTOR_OPENLOOP_MAX_V, MOTOR_OPENLOOP_MAX_V);
    }
    else
    {
        id_ref = FOC_Clamp(m->target_id, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
        iq_ref = FOC_Clamp(m->target_iq, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

        float ud_ff, uq_ff;
        CtrlCurrent_GetDecoupleFF(m, id_ref, iq_ref, &ud_ff, &uq_ff);
        m->ud = FOC_Clamp(PID_Step(&m->pid_id, id_ref - m->id, FAST_LOOP_DT) + ud_ff,-m->pid_id.out_limit, m->pid_id.out_limit);
        m->uq = FOC_Clamp(PID_Step(&m->pid_iq, iq_ref - m->iq, FAST_LOOP_DT) + uq_ff,-m->pid_iq.out_limit, m->pid_iq.out_limit);
    }

    /* 8. 反 Park → 可选死区补偿 → SVPWM 输出，并向观测器管线压入本拍电压 */
    float u_ctrl_a, u_ctrl_b;
    FOC_InvPark(m->ud, m->uq, sin_t, cos_t, &u_ctrl_a, &u_ctrl_b);
    m->u_alpha = u_ctrl_a;
    m->u_beta = u_ctrl_b;
    CompDeadtime_Apply(m, id_ref, iq_ref, sin_t, cos_t, &m->u_alpha, &m->u_beta);

    if (calib_closed)
    {
        MotorCalib_FastPostTick(m, sin_t, cos_t);
    }

    float sat_scale = FOC_SVPWM(m->u_alpha, m->u_beta, &m->modulation, &m->duty_a, &m->duty_b, &m->duty_c);
    Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c);
    Obs_PushVoltage(m, u_ctrl_a, u_ctrl_b, sat_scale);
}

/**
  * @brief  1kHz 低速外环主线（由 TIM2 更新中断驱动）。
  *         流程：母线刷新与差分测速 → 慢速保护 → 位置环 → 速度环 → 原子提交电流给定。
  */
void Motor_SlowLoop_1kHz(Motor_t *m)
{
    Motor_UpdateVbus(m);

    /* 1. 机械位置累计与差分测速 */
    float angle = m->mech_angle;
    float raw_rpm = m->speed_rpm;

    if (!m->pos_inited)
    {
        m->prev_mech_angle = angle;
        m->pos_inited = true;
    }
    else
    {
        float delta = FOC_WrapPi(angle - m->prev_mech_angle);
        m->prev_mech_angle = angle;
        m->total_pos += delta;

        raw_rpm = (delta / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        m->speed_rpm += alpha * (raw_rpm - m->speed_rpm);
    }

    /* 2. 慢速保护（母线过欠压、编码器失联） */
    if (Protect_CheckSlow(m))
    {
        Motor_EmergencyStop(m);
        return;
    }

    /* 3. 校准与无感模式各自接管外环 */
    if (m->state == MOTOR_STATE_CALIB)
    {
        MotorCalib_SlowLoop(m);
        return;
    }
    if (m->state != MOTOR_STATE_RUN)
    {
        return;
    }
    if (m->mode == CTRL_MODE_SENSORLESS)
    {
        Sensorless_SlowTick(m);
        return;
    }

    /* 4. 位置环 / 速度斜坡生成转速指令 */
    if (m->mode == CTRL_MODE_POSITION)
    {
        m->vel_ref = PID_Step(&m->pid_pos, m->target_pos - m->total_pos, SLOW_LOOP_DT);
    }
    else if (m->mode == CTRL_MODE_SPEED)
    {
        float vel_cmd = FOC_Clamp(m->target_vel, -MOTOR_MAX_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
        m->vel_ref = FOC_RampTo(m->vel_ref, vel_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);
    }
    else
    {
        return;
    }

    /* 5. 速度环（经典 PI 或一阶 LADRC）+ 可选摩擦/齿槽前馈 */
    float iq_ff = CompMotor_GetSpeedIqFF(m);
#if ENABLE_SPEED_LADRC
    float iq_base = LADRC_Step(&m->ladrc_speed, m->vel_ref, raw_rpm, SLOW_LOOP_DT);
#else
    float fb_rpm = CompMotor_FilterSpeed(m->mech_angle, m->speed_rpm, m->vel_ref);
    float iq_base = PID_Step(&m->pid_speed, m->vel_ref - fb_rpm, SLOW_LOOP_DT);
#endif
    float iq_ref = FOC_Clamp(iq_base + iq_ff, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

    /* 6. 关中断原子提交 q 轴电流指令 */
    uint32_t crit = FOC_CritEnter();
    if (m->state == MOTOR_STATE_RUN && (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION))
    {
        m->target_iq = iq_ref;
    }
    FOC_CritExit(crit);
}