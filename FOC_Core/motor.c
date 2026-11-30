/**
  ******************************************************************************
  * @file    motor.c
  * @brief   电机控制核心模块实现。
  *          双节拍控制架构：
  *           + 20kHz 快环：采样 → 快速保护 → 校准/闭环 FOC → 死区补偿 → SVPWM
  *           + 1kHz 慢环：位置累计/测速 → 慢速保护 → 位置环 → 速度环 → 前馈叠加
  * @note    使能/停机/急停/清故障均关中断原子切换状态，避免与中断竞态；
  *          校准任务经 MotorCalib 调度器分发到各辨识模块。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "motor_config.h"
#include "foc_math.h"
#include "foc_port.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include "comp_deadtime.h"
#include "comp_motor.h"
#include "motor_calib.h"
#include <math.h>
#include <string.h>

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  刷新母线电压与 SVPWM 调制预计算参数。
  * @param  m 电机结构体指针
  * @retval None
  * @note   浮点除法和预计算在开中断状态完成，
  *         临界区只负责提交结果，尽量缩短关中断时间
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
  * @brief  根据电机本体参数与目标带宽，自动计算电流环 PI 参数。
  * @param  m 电机结构体指针
  * @retval None
  * @note   采用典型极点配置法：Kp = ωc·L，Ki = ωc·R，保证电流环临界阻尼特性；
  *         参数辨识完成后调用，自动适配电机带宽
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
  * @brief  复位所有控制器与补偿模块状态，消除历史积分残留。
  * @param  m 电机结构体指针
  * @retval None
  * @note   模式切换、停机、故障恢复时调用，避免状态冲击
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
    PID_Reset(&m->pid_pos);

    CompMotor_Reset();
    CompDeadtime_Reset();
    Protect_Reset();

    m->vel_ref = 0.0f;
    m->ud = m->uq = 0.0f;
    m->u_alpha = m->u_beta = 0.0f;
    m->u_eff_alpha = m->u_eff_beta = 0.0f;
}

/**
  * @brief  电机控制模块整体初始化：加载默认参数、初始化控制器与补偿模块。
  * @param  m 电机结构体指针
  * @retval None
  */
void Motor_Init(Motor_t *m)
{
    memset(m, 0, sizeof(*m));

    m->state = MOTOR_STATE_IDLE;
    m->mode = CTRL_MODE_OPENLOOP;

    Motor_UpdateVbus(m);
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
    Bsp_PWM_Disable();
}

/**
  * @brief  使能电机，切换到指定控制模式。
  * @param  m 电机结构体指针
  * @param  mode 目标控制模式
  * @retval true  使能成功
  * @retval false 状态/母线/编码器校验未通过
  * @note   关中断原子操作，保证状态切换的完整性，避免中断竞态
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

    if (mode != CTRL_MODE_OPENLOOP && Bsp_Encoder_GetAgeMs() > PROTECT_ENC_TIMEOUT_MS)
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

    m->vel_ref = m->speed_rpm;
    m->target_id = 0.0f;

    if (mode == CTRL_MODE_POSITION)
    {
        m->target_pos = m->total_pos;
    }

    if (mode == CTRL_MODE_SPEED || mode == CTRL_MODE_POSITION)
    {
        m->target_iq = 0.0f;
    }

    m->mode = mode;
    m->state = MOTOR_STATE_RUN;
    Bsp_PWM_Enable();

    FOC_CritExit(crit);
    return true;
}

/**
  * @brief  正常停机：关断 PWM，复位控制器，回到空闲状态。
  * @param  m 电机结构体指针
  * @retval None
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
  * @brief  紧急停机：立即关断 PWM，锁存故障状态。
  * @param  m 电机结构体指针
  * @retval None
  * @note   优先级最高，由保护逻辑、外部急停触发
  */
void Motor_EmergencyStop(Motor_t *m)
{
    uint32_t crit = FOC_CritEnter();

    Bsp_PWM_Disable();
    m->state = MOTOR_STATE_FAULT;
    MotorCalib_Abort(m);
    m->target_id = 0.0f;
    m->target_iq = 0.0f;
    m->u_eff_alpha = m->u_eff_beta = 0.0f;

    FOC_CritExit(crit);
}

/**
  * @brief  清除故障状态，恢复到空闲模式。
  * @param  m 电机结构体指针
  * @retval true  清除成功（或本就无故障）
  * @retval false 故障条件未消除（母线电压仍异常）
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
  * @brief  启动指定参数校准任务。
  * @param  m 电机结构体指针
  * @param  task 校准任务类型
  * @retval true  启动成功
  * @retval false 状态/母线/编码器校验未通过，或调度器拒绝
  */
bool Motor_StartCalib(Motor_t *m, CalibTask_t task)
{
    if (!m || task == CALIB_NONE)
    {
        return false;
    }

    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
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
  * @brief  校准主循环处理：调用校准调度器的离线解算逻辑。
  * @param  m 电机结构体指针
  * @retval None
  * @note   在主循环调用，不占用中断时间
  */
void Motor_ProcessCalibration(Motor_t *m)
{
    MotorCalib_Process(m);
}

/**
  * @brief  20kHz 高速电流环主函数，运行在 PWM 更新中断中。
  *         流程：采样 → 快速保护 → 校准/闭环 FOC → 死区补偿 → SVPWM 输出。
  * @param  m 电机结构体指针
  * @retval None
  */
void Motor_FastLoop_20kHz(Motor_t *m)
{
    /* 1. 传感器采样与角度预处理 */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    float raw_angle = Bsp_Encoder_GetAngleRad();

    m->mech_angle = FOC_WrapAngle((float)m->encoder_sign * raw_angle);
    m->mech_angle = CompMotor_LinearizeAngle(m->mech_angle);

    /* 2. 快速保护检测：过流立即急停 */
    if (Protect_CheckFast(m))
    {
        Motor_EmergencyStop(m);
        return;
    }

    /* 3. 校准模式分支处理 */
    bool calib_closed = (m->state == MOTOR_STATE_CALIB) && MotorCalib_UsesClosedLoop();

    /* 开环电压注入型校准（零位、RL 辨识） */
    if (m->state == MOTOR_STATE_CALIB && !calib_closed)
    {
        if (MotorCalib_FastVoltageTick(m, raw_angle, &m->u_alpha, &m->u_beta))
        {
            float sat_scale = FOC_SVPWM_Cached(m->u_alpha, m->u_beta, &m->modulation,
                                               &m->duty_a, &m->duty_b, &m->duty_c);
            m->u_eff_alpha = m->u_alpha * sat_scale;
            m->u_eff_beta = m->u_beta * sat_scale;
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

    /* 4. 电角度计算 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        float omega_e = m->openloop_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
        m->elec_angle = FOC_WrapAngle(m->elec_angle + omega_e * FAST_LOOP_DT);
    }
    else
    {
        m->elec_angle = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    }

    float sin_t, cos_t;
    FOC_SinCos(m->elec_angle, &sin_t, &cos_t);

    /* 5. 电流采样坐标变换：ABC → αβ → dq */
    float i_alpha, i_beta;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &m->id, &m->iq);

    /* 6. 电压指令生成（仅在此处对电流给定限幅一次，供 PI 与死区补偿共用） */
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
        m->ud = PID_Step(&m->pid_id, id_ref - m->id, FAST_LOOP_DT);
        m->uq = PID_Step(&m->pid_iq, iq_ref - m->iq, FAST_LOOP_DT);
    }

    /* 7. 反 Park 变换（纯控制电压） + 死区电压补偿 */
    float u_ctrl_a, u_ctrl_b;
    FOC_InvPark(m->ud, m->uq, sin_t, cos_t, &u_ctrl_a, &u_ctrl_b);
    m->u_alpha = u_ctrl_a;
    m->u_beta = u_ctrl_b;
    CompDeadtime_Apply(m, id_ref, iq_ref, sin_t, cos_t, &m->u_alpha, &m->u_beta);

    /* 闭环校准后置采样（m->u_alpha/u_beta 保持为总电压指令，饱和检测口径不变） */
    if (calib_closed)
    {
        MotorCalib_FastPostTick(m, sin_t, cos_t);
    }

    /* 8. SVPWM 调制 + 定子有效电压重构 + 占空比输出 */
    float sat_scale = FOC_SVPWM_Cached(m->u_alpha, m->u_beta, &m->modulation,
                                       &m->duty_a, &m->duty_b, &m->duty_c);
    if (sat_scale <= 0.0f)
    {
        m->u_eff_alpha = 0.0f;
        m->u_eff_beta = 0.0f;
    }
    else if (sat_scale < 1.0f)
    {
        /* 饱和时 PWM 输出 sat_scale * u_svpwm，硬件死区压降仍为 (u_svpwm - u_ctrl)，
           定子有效电压 = sat_scale * u_svpwm - (u_svpwm - u_ctrl) = u_ctrl - (1 - sat_scale) * u_svpwm */
        float clip = 1.0f - sat_scale;
        m->u_eff_alpha = u_ctrl_a - clip * m->u_alpha;
        m->u_eff_beta = u_ctrl_b - clip * m->u_beta;
    }
    else
    {
        m->u_eff_alpha = u_ctrl_a;
        m->u_eff_beta = u_ctrl_b;
    }

    Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c);
}

/**
  * @brief  1kHz 低速环主函数，运行在定时器中断或主循环。
  *         流程：位置累计/测速 → 慢速保护 → 位置环 → 速度环 → 前馈叠加。
  * @param  m 电机结构体指针
  * @retval None
  */
void Motor_SlowLoop_1kHz(Motor_t *m)
{
    Motor_UpdateVbus(m);

    /* 1. 机械位置累计与差分测速 */
    float angle = m->mech_angle;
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

        float raw_rpm = (delta / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        m->speed_rpm += alpha * (raw_rpm - m->speed_rpm);
    }

    /* 2. 慢速保护检测 */
    if (Protect_CheckSlow(m))
    {
        Motor_EmergencyStop(m);
        return;
    }

    /* 3. 校准模式低速处理 */
    if (m->state == MOTOR_STATE_CALIB)
    {
        MotorCalib_SlowLoop(m);
        return;
    }

    if (m->state != MOTOR_STATE_RUN)
    {
        return;
    }

    /* 4. 外环生成转速指令：位置环 PI / 速度斜坡，其余模式不执行外环 */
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

    /* 5. 公共速度环：谐波修正反馈 + PI 输出，叠加前馈（摩擦 + 齿槽）后限幅 */
    float iq_ff = CompMotor_GetSpeedIqFF(m);
    float fb_rpm = CompMotor_FilterSpeed(m->mech_angle, m->speed_rpm, m->vel_ref);
    float iq_pi = PID_Step(&m->pid_speed, m->vel_ref - fb_rpm, SLOW_LOOP_DT);
    float iq_ref = FOC_Clamp(iq_pi + iq_ff, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

    /* 6. 关中断原子提交电流指令：确认仍在运行且模式未被抢占，防止与停机/急停竞态 */
    uint32_t crit = FOC_CritEnter();
    if (m->state == MOTOR_STATE_RUN && (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION))
    {
        m->target_iq = iq_ref;
    }
    FOC_CritExit(crit);
}