//
// Created by Administrator on 2026/11/28.
//

#include "motor.h"
#include "motor_config.h"
#include "foc_math.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <string.h>
#if ENABLE_CALIB_ZERO
#include "calib_zero.h"
#endif
static float Clamp(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float RampTo(float current, float target, float max_step)
{
    float diff = target - current;
    if (diff >  max_step) return current + max_step;
    if (diff < -max_step) return current - max_step;
    return target;
}

void Motor_Init(Motor_t *m)
{
    memset(m, 0, sizeof(*m));
    m->state = MOTOR_STATE_IDLE;
    m->mode  = CTRL_MODE_OPENLOOP;
    m->vbus  = Bsp_ADC_GetVbus();
    m->encoder_sign = MOTOR_ENCODER_SIGN;
    m->elec_zero    = MOTOR_ELEC_ZERO_RAD;
    // 按经典极零点对消法整定电流环 PI：Kp = ωc * L, Ki = ωc * Rs
    float wc    = FOC_TWO_PI * CURRENT_LOOP_BW_HZ;
    float u_lim = (m->vbus > 5.0f ? m->vbus : 24.0f) * 0.4f;
    PID_Init(&m->pid_id, wc * MOTOR_LD_H, wc * MOTOR_RS_OHM, u_lim);
    PID_Init(&m->pid_iq, wc * MOTOR_LQ_H, wc * MOTOR_RS_OHM, u_lim);
    // 2. 速度环 PI（输入 rpm 误差，输出目标电流 Iq）
    PID_Init(&m->pid_speed, SPEED_LOOP_KP, SPEED_LOOP_KI, MOTOR_MAX_CURRENT_A);
    // 3. 位置环纯 P（输入 rad 误差，输出目标转速 rpm）
    PID_Init(&m->pid_pos, POS_LOOP_KP, 0.0f, POS_MAX_SPEED_RPM);
    Protect_Reset();
    Bsp_PWM_Disable();
}

bool Motor_Enable(Motor_t *m, CtrlMode_t mode)
{
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
        return false;

    // 启动前检查母线电压是否处于安全窗口
    m->vbus = Bsp_ADC_GetVbus();
    if (m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
        return false;

    // 闭环模式启动前要求编码器已有有效帧
    if (mode != CTRL_MODE_OPENLOOP && Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
        return false;

    // 同步当前母线电压对应的电流环输出限幅，并清空历史积分
    float u_lim = 2.0f * (PWM_DUTY_MAX - 0.5f) * FOC_INV_SQRT3 * 0.95f * m->vbus;
    m->pid_id.out_limit = u_lim;
    m->pid_iq.out_limit = u_lim;
    PID_Reset(&m->pid_id);
    PID_Reset(&m->pid_iq);
    PID_Reset(&m->pid_speed);
    PID_Reset(&m->pid_pos);
    Protect_Reset();

    // 关中断原子切换状态并开启桥臂
    __disable_irq();
    // 无扰切入：速度斜坡从当前实测转速起步；位置模式以当前位置为起点防猛冲
    m->vel_ref = m->speed_rpm;
    if (mode == CTRL_MODE_POSITION)
        m->target_pos = m->total_pos;
    if (mode == CTRL_MODE_SPEED || mode == CTRL_MODE_POSITION)
        m->target_iq = 0.0f;
    m->mode  = mode;
    m->state = MOTOR_STATE_RUN;
    Bsp_PWM_Enable();
    __enable_irq();

    return true;
}

void Motor_Disable(Motor_t *m)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Bsp_PWM_Disable();
    PID_Reset(&m->pid_id);
    PID_Reset(&m->pid_iq);
    PID_Reset(&m->pid_speed);
    PID_Reset(&m->pid_pos);
    m->target_iq = 0.0f;
    m->vel_ref   = 0.0f;
    m->ud = m->uq = 0.0f;
    m->u_alpha = m->u_beta = 0.0f;
    m->duty_a = m->duty_b = m->duty_c = 0.5f;
    if (m->state != MOTOR_STATE_FAULT)
        m->state = MOTOR_STATE_IDLE;
    __set_PRIMASK(primask);
}

void Motor_EmergencyStop(Motor_t *m)
{
    __disable_irq();
    Bsp_PWM_Disable();
    m->target_iq = 0.0f;
    m->state = MOTOR_STATE_FAULT;
    __enable_irq();
}

bool Motor_ClearFault(Motor_t *m)
{
    if (m->state != MOTOR_STATE_FAULT) return true;

    m->vbus = Bsp_ADC_GetVbus();
    if (m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
        return false;

    __disable_irq();
    Bsp_PWM_Disable();
    m->fault_code = FAULT_NONE;
    m->state      = MOTOR_STATE_IDLE;
    Protect_Reset();
    __enable_irq();
    return true;
}

bool Motor_StartCalib(Motor_t *m)
{
#if ENABLE_CALIB_ZERO
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
        return false;

    m->vbus = Bsp_ADC_GetVbus();
    if (m->vbus < PROTECT_VBUS_MIN_V || m->vbus > PROTECT_VBUS_MAX_V)
        return false;

    if (Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
        return false;

    CalibZero_Start();
    Protect_Reset();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    m->state = MOTOR_STATE_CALIB;
    Bsp_PWM_Enable();
    __set_PRIMASK(primask);
    return true;
#else
    (void)m;
    return false;
#endif
}


/* ============================================================================
* 20kHz 快环：采样 -> 过流保护 -> 电角度 -> Clarke/Park -> 电流 PI -> SVPWM
* ============================================================================ */
void Motor_FastLoop_20kHz(Motor_t *m)
{
    // 1. 采样三相电流与编码器角度，立即做硬过流检查
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    float raw_angle = Bsp_Encoder_GetAngleRad();
    m->mech_angle   = FOC_WrapAngle((float)m->encoder_sign * raw_angle);
    if (Protect_CheckFast(m))
    {
        Motor_EmergencyStop(m);
        return;
    }

#if ENABLE_CALIB_ZERO
    if (m->state == MOTOR_STATE_CALIB)
    {
        if (CalibZero_FastTick(m, raw_angle, &m->u_alpha, &m->u_beta))
        {
            FOC_SVPWM(m->u_alpha, m->u_beta, m->vbus, (PWM_DUTY_MAX - 0.5f),&m->duty_a, &m->duty_b, &m->duty_c);
            Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c);
        }
        else
        {
            Motor_Disable(m);
            m->pos_inited = false;
            m->speed_rpm  = 0.0f;
        }
        return;
    }
#endif

    if (m->state != MOTOR_STATE_RUN)
        return;

    // 2. 获取电角度：开环模式自增角度；闭环模式用编码器换算
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        float omega_e = m->openloop_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
        m->elec_angle = FOC_WrapAngle(m->elec_angle + omega_e * FAST_LOOP_DT);
    }
    else
    {
        m->elec_angle = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    }
    float sin_t,cos_t;
    FOC_SinCos(m->elec_angle, &sin_t, &cos_t);
    // 3. Clarke + Park 变换：得到旋转坐标系下的实际 (id, iq)
    float i_alpha,i_beta;
    FOC_Clarke(m->ia,m->ib,&i_alpha,&i_beta);
    FOC_Park(i_alpha,i_beta,sin_t,cos_t,&m->id,&m->iq);

    // 4. 计算目标 dq 电压
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        m->ud = 0.0f;
        m->uq = Clamp(m->openloop_uq, -MOTOR_OPENLOOP_MAX_V, MOTOR_OPENLOOP_MAX_V);
    }
    else
    {
        float iq_ref = Clamp(m->target_iq, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
        m->ud = PID_Step(&m->pid_id, 0.0f   - m->id, FAST_LOOP_DT);
        m->uq = PID_Step(&m->pid_iq, iq_ref - m->iq, FAST_LOOP_DT);
    }
    // 5. 反 Park -> SVPWM -> 写硬件占空比
    FOC_InvPark(m->ud, m->uq, sin_t, cos_t, &m->u_alpha, &m->u_beta);
    FOC_SVPWM(m->u_alpha, m->u_beta, m->vbus, (PWM_DUTY_MAX - 0.5f),&m->duty_a, &m->duty_b, &m->duty_c);
    Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c);
}

/* ============================================================================
* 1kHz 慢环：多圈位置/测速 -> 慢环保护 -> 位置 P -> 速度 PI -> 输出 target_iq
* ============================================================================ */
void Motor_SlowLoop_1kHz(Motor_t *m)
{
    m->vbus = Bsp_ADC_GetVbus();
    // 1. 多圈位置解绕与一阶低通测速（即便在 IDLE 态也持续更新，手拧即可观察转速）
    float angle = m->mech_angle;
    if (!m->pos_inited)
    {
        m->prev_mech_angle = angle;
        m->pos_inited = true;
    }
    else
    {
        float delta = angle - m->prev_mech_angle;
        if (delta > FOC_PI) delta -= FOC_TWO_PI;
        if (delta < -FOC_PI) delta += FOC_TWO_PI;
        m->prev_mech_angle = angle;
        m->total_pos += delta;
        float raw_rpm = (delta / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        m->speed_rpm += alpha * (raw_rpm - m->speed_rpm);
    }
    // 2. 慢环物理保护（母线过压/欠压、编码器超时）
    if (Protect_CheckSlow(m))
    {
        Motor_EmergencyStop(m);
    }
    if (m->state != MOTOR_STATE_RUN)
        return;

    // 3. 串级外环：位置 P -> 速度 PI -> 输出目标电流给 20kHz 电流环
    if (m->mode == CTRL_MODE_POSITION)
    {
        m->vel_ref   = PID_Step(&m->pid_pos, m->target_pos - m->total_pos, SLOW_LOOP_DT);
        m->target_iq = PID_Step(&m->pid_speed, m->vel_ref - m->speed_rpm, SLOW_LOOP_DT);
    }
    else if (m->mode == CTRL_MODE_SPEED)
    {
        float vel_cmd = Clamp(m->target_vel, -MOTOR_MAX_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
        m->vel_ref    = RampTo(m->vel_ref, vel_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);
        m->target_iq  = PID_Step(&m->pid_speed, m->vel_ref - m->speed_rpm, SLOW_LOOP_DT);
    }
}