/**
  * @file motor.c
  * @brief 经典三环 FOC 核心实现（20 kHz 电流环 + 20 分频 1 kHz 速度/位置环）
  * @note 阅读顺序：Motor_FastLoop_20kHz -> Motor_RunCurrentLoop -> Motor_SlowLoop_1kHz
  */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include "motor_config.h"
#include "foc_math.h"
#include "foc_port.h"
#include "bsp_config.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include <math.h>
#include <string.h>

/* 进阶补偿插槽：FOC_ENABLE_COMP = 0 时退化为空内联，可脱离 Addons/Comp 独立编译 */
#ifndef FOC_ENABLE_COMP
#define FOC_ENABLE_COMP 0
#endif /* FOC_ENABLE_COMP */

#if FOC_ENABLE_COMP
#include "comp.h"
#else
static inline void Comp_Reset(void)
{
}

static inline void Comp_Voltage(Motor_t *m)
{
    (void)m;
}

static inline void Comp_Duty(Motor_t *m, float sin_t, float cos_t)
{
    (void)m;
    (void)sin_t;
    (void)cos_t;
}

static inline void Comp_SpeedIn(Motor_t *m)
{
    (void)m;
}

static inline void Comp_SpeedOut(Motor_t *m)
{
    (void)m;
}
#endif /* FOC_ENABLE_COMP */

#define MOTOR_SLOW_DIV ((uint8_t)(BSP_PWM_FREQ_HZ * SLOW_LOOP_DT + 0.5f))

/* 私有函数声明 --------------------------------------------------------------*/
static void Motor_CalcCurrentPI(float l_h, float rs_ohm, float bw_hz, float ts_s,
                                float *kp_out, float *ki_out);
static void Motor_ResetLoops(Motor_t *m);
static void Motor_RunCurrentLoop(Motor_t *m);
static void Motor_SlowLoop_1kHz(Motor_t *m);

/* 对外函数 ------------------------------------------------------------------*/

/**
  * @brief 初始化电机句柄、三环控制器与外设状态
  * @param m 电机句柄
  */
void Motor_Init(Motor_t *m)
{
    memset(m, 0, sizeof(*m));

    m->state = MOTOR_STATE_IDLE;
    m->mode = CTRL_MODE_OPENLOOP;
    m->vbus = Bsp_ADC_GetVbus();
    m->temp_c = Bsp_ADC_GetTempC();
    m->encoder_sign = MOTOR_ENCODER_SIGN;
    m->elec_zero = MOTOR_ELEC_ZERO_RAD;
    m->rs = MOTOR_RS_OHM;
    m->ld = MOTOR_LD_H;
    m->lq = MOTOR_LQ_H;
    m->flux_linkage = MOTOR_FLUX_WB;

    Motor_UpdateCurrentPI(m);
    PID_Init(&m->pid_speed, SPEED_LOOP_KP, SPEED_LOOP_KI, MOTOR_MAX_CURRENT_A);
    PID_Init(&m->pid_pos, POS_LOOP_KP, 0.0f, POS_MAX_SPEED_RPM);

    Comp_Reset();
    Protect_Reset();
    Bsp_PWM_Disable();
}

/**
  * @brief 按当前句柄 Rs/Ld/Lq 重新整定电流环 PI 参数（离散 Z 域零极点对消）
  * @param m 电机句柄
  */
void Motor_UpdateCurrentPI(Motor_t *m)
{
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, BSP_PWM_DUTY_MARGIN);
    float kp_d = 0.0f;
    float ki_d = 0.0f;
    float kp_q = 0.0f;
    float ki_q = 0.0f;

    Motor_CalcCurrentPI(m->ld, m->rs, CURRENT_LOOP_BW_HZ, BSP_FAST_LOOP_DT, &kp_d, &ki_d);
    Motor_CalcCurrentPI(m->lq, m->rs, CURRENT_LOOP_BW_HZ, BSP_FAST_LOOP_DT, &kp_q, &ki_q);

    PID_Init(&m->pid_id, kp_d, ki_d, u_lim);
    PID_Init(&m->pid_iq, kp_q, ki_q, u_lim);
}

/**
  * @brief 使能电机并切换至指定控制模式
  * @param m 电机句柄
  * @param mode 目标控制模式
  * @retval true 使能成功；false 参数非法、保护不满足或状态不允许
  */
bool Motor_Enable(Motor_t *m, CtrlMode_t mode)
{
    if ((uint8_t)mode > (uint8_t)CTRL_MODE_POSITION ||
        m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        return false;
    }

    float vbus = Bsp_ADC_GetVbus();
    float temp_c = Bsp_ADC_GetTempC();
    if (!(vbus >= PROTECT_VBUS_MIN_V && vbus <= PROTECT_VBUS_MAX_V) ||
        !(temp_c >= -273.15f && temp_c <= PROTECT_TEMP_MAX_C))
    {
        return false;
    }
    if (mode != CTRL_MODE_OPENLOOP && !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS))
    {
        return false;
    }

    uint32_t irq = FOC_CritEnter();
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        FOC_CritExit(irq);
        return false;
    }

    m->vbus = vbus;
    m->temp_c = temp_c;
    Motor_ResetLoops(m);

    /* 无扰切入：速度参考从当前转速起步，位置模式锁定当前位置防突跳 */
    m->speed_ref = m->speed_rpm;
    if (mode == CTRL_MODE_POSITION)
    {
        m->target_pos = m->total_pos;
    }

    if (!Bsp_PWM_Enable())
    {
        FOC_CritExit(irq);
        return false;
    }

    m->mode = mode;
    m->state = MOTOR_STATE_RUN;
    FOC_CritExit(irq);
    return true;
}

/**
  * @brief 主动关断电机（保留已锁存的 FAULT 状态）
  * @param m 电机句柄
  */
void Motor_Disable(Motor_t *m)
{
    uint32_t irq = FOC_CritEnter();
    Bsp_PWM_Disable();
    Motor_ResetLoops(m);
    m->duty_a = 0.5f;
    m->duty_b = 0.5f;
    m->duty_c = 0.5f;

    if (m->state != MOTOR_STATE_FAULT)
    {
        m->state = MOTOR_STATE_IDLE;
    }
    FOC_CritExit(irq);
}

/**
  * @brief 故障锁存：立即关断功率级并记录故障位
  * @param m 电机句柄
  * @param fault_bits 故障位组合（FaultFlags_t 按位或）
  */
void Motor_Fault(Motor_t *m, uint16_t fault_bits)
{
    uint32_t irq = FOC_CritEnter();
    Bsp_PWM_Disable();
    m->fault_code |= fault_bits;
    m->state = MOTOR_STATE_FAULT;
    m->target_id = 0.0f;
    m->target_iq = 0.0f;
    m->id_ref = 0.0f;
    m->iq_ref = 0.0f;
    FOC_CritExit(irq);
}

/**
  * @brief 清除故障锁存（硬件条件恢复后允许回到待命态）
  * @param m 电机句柄
  * @retval true 已处于待命或清除成功；false 母线或温度仍不满足
  */
bool Motor_ClearFault(Motor_t *m)
{
    if (m->state != MOTOR_STATE_FAULT)
    {
        return true;
    }

    float vbus = Bsp_ADC_GetVbus();
    float temp_c = Bsp_ADC_GetTempC();
    if (!(vbus >= PROTECT_VBUS_MIN_V && vbus <= PROTECT_VBUS_MAX_V) ||
        !(temp_c >= -273.15f && temp_c <= PROTECT_TEMP_MAX_C))
    {
        return false;
    }

    uint32_t irq = FOC_CritEnter();
    Bsp_PWM_Disable();
    m->fault_code = FAULT_NONE;
    m->state = MOTOR_STATE_IDLE;
    Protect_Reset();
    FOC_CritExit(irq);
    return true;
}

/**
  * @brief 20 kHz FOC 快环入口（每 50 μs 执行一次，20 分频驱动 1 kHz 慢环）
  * @param m 电机句柄
  */
void Motor_FastLoop_20kHz(Motor_t *m)
{
    /* 1. 读取传感器物理量（待命与故障态同样刷新） */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    m->vbus = Bsp_ADC_GetVbus();
    m->mech_angle = FOC_WrapAngle((float)m->encoder_sign * Bsp_Encoder_GetAngleRad());

    /* 2. 运行态执行 20 kHz 电流环 */
    if (m->state == MOTOR_STATE_RUN)
    {
        Motor_RunCurrentLoop(m);
    }

    /* 3. 20 分频同步执行 1 kHz 速度/位置环 */
    if (++m->slow_div >= MOTOR_SLOW_DIV)
    {
        m->slow_div = 0U;
        Motor_SlowLoop_1kHz(m);
    }
}

/* 私有函数实现 --------------------------------------------------------------*/

/* 离散 Z 域精确零极点对消整定：a = exp(-Rs*Ts/L), k_ol = 1 - exp(-wc*Ts) */
static void Motor_CalcCurrentPI(float l_h, float rs_ohm, float bw_hz, float ts_s,
                                float *kp_out, float *ki_out)
{
    float wc = FOC_TWO_PI * bw_hz;
    float a = expf(-rs_ohm * ts_s / l_h);
    float k_ol = 1.0f - expf(-wc * ts_s);

    *kp_out = rs_ohm * a * k_ol / (1.0f - a);
    *ki_out = rs_ohm * k_ol / ts_s;
}

/* 20 kHz 经典 FOC 电流环主流程（共 6 步） */
static void Motor_RunCurrentLoop(Motor_t *m)
{
    /* 1. 快速软过流保护 */
    uint16_t fault = Protect_CheckFast(m->ia, m->ib, m->ic);
    if (fault != FAULT_NONE)
    {
        Motor_Fault(m, fault);
        return;
    }

    /* 2. Clarke 变换（ABC -> αβ）与换相电角度 */
    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);

    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        float omega_ol = m->openloop_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
        m->elec_angle = FOC_WrapAngle(m->elec_angle + omega_ol * BSP_FAST_LOOP_DT);
    }
    else
    {
        m->elec_angle = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    }

    /* 3. 正余弦与 Park 变换（αβ -> dq） */
    float sin_t = 0.0f;
    float cos_t = 0.0f;
    FOC_SinCos(m->elec_angle, &sin_t, &cos_t);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &m->id, &m->iq);

    /* 4. 生成基本 dq 电压指令 (ud, uq) 并执行电压层补偿 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        m->id_ref = 0.0f;
        m->iq_ref = 0.0f;
        m->ud = 0.0f;
        m->uq = FOC_Clamp(m->openloop_uq, -MOTOR_OPENLOOP_MAX_V, MOTOR_OPENLOOP_MAX_V);
    }
    else
    {
        m->id_ref = FOC_Clamp(m->target_id, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
        m->iq_ref = (m->mode == CTRL_MODE_TORQUE)
                    ? FOC_Clamp(m->target_iq, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A)
                    : FOC_Clamp(m->iq_ref, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

        m->ud = PID_Step(&m->pid_id, m->id_ref - m->id, BSP_FAST_LOOP_DT);
        m->uq = PID_Step(&m->pid_iq, m->iq_ref - m->iq, BSP_FAST_LOOP_DT);
    }
    Comp_Voltage(m);

    /* 5. 反 Park（dq -> αβ）+ SVPWM + 占空比层死区补偿 */
    float u_alpha = 0.0f;
    float u_beta = 0.0f;
    FOC_InvPark(m->ud, m->uq, sin_t, cos_t, &u_alpha, &u_beta);

    if (FOC_SVPWM(u_alpha, u_beta, m->vbus, BSP_PWM_DUTY_MARGIN,&m->duty_a, &m->duty_b, &m->duty_c))
    {
        Comp_Duty(m, sin_t, cos_t);
    }

    /* 6. 写入硬件 PWM（BSP 内部自带并发门控与 NaN 拦截） */
    if (!Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c))
    {
        Motor_Fault(m, FAULT_PWM_INVALID);
    }
}

/* 1 kHz 外环慢环：位置累计与测速 -> 保护 -> 外环目标 -> 速度 PI */
static void Motor_SlowLoop_1kHz(Motor_t *m)
{
    float angle = m->mech_angle;
    m->temp_c = Bsp_ADC_GetTempC();

    /* 1. 位置累计与 1 kHz 差分测速（待命态同样更新） */
    if (!m->pos_inited)
    {
        m->prev_mech_angle = angle;
        m->pos_inited = true;
    }
    else
    {
        float d_mech = FOC_WrapPi(angle - m->prev_mech_angle);
        m->prev_mech_angle = angle;
        m->total_pos += d_mech;

        float raw_rpm = (d_mech / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        m->speed_rpm += alpha * (raw_rpm - m->speed_rpm);
    }

    if (m->state != MOTOR_STATE_RUN)
    {
        /* 保持测速净化内部历史同步，切入 RUN 无跳变 */
        Comp_SpeedIn(m);
        return;
    }

    /* 2. 慢速物理保护 */
    bool enc_lost = (m->mode != CTRL_MODE_OPENLOOP) && !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS);
    uint16_t fault = Protect_CheckSlow(m->vbus, m->temp_c, enc_lost,
                                      m->speed_rpm, m->id, m->iq, m->mode != CTRL_MODE_OPENLOOP);
    if (fault != FAULT_NONE)
    {
        Motor_Fault(m, fault);
        return;
    }

    /* 3. 外环目标生成（位置 P / 速度斜坡）与输入补偿（启用板级净化时覆盖基础差分转速） */
    if (m->mode == CTRL_MODE_POSITION)
    {
        m->speed_ref = PID_Step(&m->pid_pos, m->target_pos - m->total_pos, SLOW_LOOP_DT);
    }
    else if (m->mode == CTRL_MODE_SPEED)
    {
        float speed_cmd = FOC_Clamp(m->target_speed, -MOTOR_MAX_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
        m->speed_ref = FOC_RampTo(m->speed_ref, speed_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);
    }
    Comp_SpeedIn(m);

    /* 4. 速度环 PI 生成基本 q 轴电流参考与输出补偿 */
    if (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION)
    {
        m->iq_ref = PID_Step(&m->pid_speed, m->speed_ref - m->speed_rpm, SLOW_LOOP_DT);
    }
    Comp_SpeedOut(m);
}

/* 复位三环积分状态、电压/电流指令及补偿/保护历史 */
static void Motor_ResetLoops(Motor_t *m)
{
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, BSP_PWM_DUTY_MARGIN);

    m->pid_id.out_limit = u_lim;
    m->pid_iq.out_limit = u_lim;
    m->pid_speed.kp = SPEED_LOOP_KP;
    m->pid_speed.ki = SPEED_LOOP_KI;

    PID_Reset(&m->pid_id);
    PID_Reset(&m->pid_iq);
    PID_Reset(&m->pid_speed);
    PID_Reset(&m->pid_pos);
    Protect_Reset();
    Comp_Reset();

    m->speed_ref = 0.0f;
    m->ud = 0.0f;
    m->uq = 0.0f;
    m->target_id = 0.0f;
    m->target_iq = 0.0f;
    m->id_ref = 0.0f;
    m->iq_ref = 0.0f;
}
