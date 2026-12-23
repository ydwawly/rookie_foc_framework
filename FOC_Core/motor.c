/**
  * @file motor.c
  * @brief 经典三环 FOC 核心实现（20 kHz 电流环 + 20 分频 1 kHz 速度/位置环）
  * @note 阅读顺序：Motor_FastLoop_20kHz -> Motor_RunCurrentLoop -> Motor_SlowLoop_1kHz
  *       20 kHz 与 1 kHz 在同一中断内串行执行，天然消除快慢环跨中断数据撕裂
  */

/* Includes */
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

/* 进阶补偿插槽：FOC_ENABLE_COMP = 0 时退化为空内联，可脱离 Addons/Comp 独立编译运行 */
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

/* 20 kHz / 1 kHz = 20 分频，确保 1 kHz 慢环严格同步于快环 */
#define MOTOR_SLOW_DIV ((uint8_t)(BSP_PWM_FREQ_HZ * SLOW_LOOP_DT + 0.5f))

/* 私有函数声明 */
static void Motor_CalcCurrentPI(float l_h, float rs_ohm, float bw_hz, float ts_s,
                                float *kp_out, float *ki_out);
static void Motor_ResetLoops(Motor_t *m);
static void Motor_RunCurrentLoop(Motor_t *m);
static void Motor_SlowLoop_1kHz(Motor_t *m);

/* 对外函数 */

/**
  * @brief 初始化电机句柄、载入默认参数与三环控制器，功率级保持安全关断
  * @param m 电机句柄
  */
void Motor_Init(Motor_t *m)
{
    memset(m, 0, sizeof(*m));

    /* 1. 初始进入待命态并载入实测母线、温度与默认电机本体参数 */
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

    /* 2. 初始化三环控制器（电流环按 Rs/Ld/Lq 自动整定，位置环采用纯 P 避免双积分超调） */
    Motor_UpdateCurrentPI(m);
    PID_Init(&m->pid_speed, SPEED_LOOP_KP, SPEED_LOOP_KI, MOTOR_MAX_CURRENT_A);
    PID_Init(&m->pid_pos, POS_LOOP_KP, 0.0f, POS_MAX_SPEED_RPM);

    /* 3. 复位补偿与保护状态，确保功率级硬件锁存关断 */
    Comp_Reset();
    Protect_Reset();
    Bsp_PWM_Disable();
}

/**
  * @brief 按当前句柄 Rs/Ld/Lq 重新整定电流环 PI 参数（离散 Z 域精确零极点对消）
  * @param m 电机句柄
  * @note 静态辨识回写新参数后也会调用本函数同步更新 d/q 轴增益
  */
void Motor_UpdateCurrentPI(Motor_t *m)
{
    /* 母线尚未上电或异常偏低时按标称 24 V 估算初始电压限幅，实际运行切入时会按实测母线刷新 */
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, BSP_PWM_DUTY_MARGIN);
    float kp_d = 0.0f;
    float ki_d = 0.0f;
    float kp_q = 0.0f;
    float ki_q = 0.0f;

    /* 凸极电机 Ld 与 Lq 不相等，两轴分别做离散零极点对消 */
    Motor_CalcCurrentPI(m->ld, m->rs, CURRENT_LOOP_BW_HZ, BSP_FAST_LOOP_DT, &kp_d, &ki_d);
    Motor_CalcCurrentPI(m->lq, m->rs, CURRENT_LOOP_BW_HZ, BSP_FAST_LOOP_DT, &kp_q, &ki_q);

    PID_Init(&m->pid_id, kp_d, ki_d, u_lim);
    PID_Init(&m->pid_iq, kp_q, ki_q, u_lim);
}

/**
  * @brief 使能电机并切换至指定控制模式（先校验硬件安全条件，再在临界区内原子切入）
  * @param m 电机句柄
  * @param mode 目标控制模式
  * @retval true 使能成功；false 参数非法、保护不满足或状态不允许
  */
bool Motor_Enable(Motor_t *m, CtrlMode_t mode)
{
    /* 1. 预检查：按无符号 32 位校验枚举边界（防 32 位枚举 ABI 窄化截断），仅允许无故障待命态切入 */
    if ((uint32_t)mode > (uint32_t)CTRL_MODE_POSITION ||
        m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        return false;
    }

    /* 2. 启动前硬件体检：母线、温度（含 NaN 拦截）及闭环必需的编码器在线状态 */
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

    /* 3. 短临界区内二次复核状态，防止期间外部硬件过流中断打入 FAULT */
    uint32_t irq = FOC_CritEnter();
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE)
    {
        FOC_CritExit(irq);
        return false;
    }

    m->vbus = vbus;
    m->temp_c = temp_c;
    Motor_ResetLoops(m);

    /* 无扰切入：速度参考从当前滑行转速起步，位置模式锁定当前位置防上电突跳 */
    m->speed_ref = m->speed_rpm;
    if (mode == CTRL_MODE_POSITION)
    {
        m->target_pos = m->total_pos;
    }

    /* 释放硬件门极锁存失败（如外部过流比较器未恢复）时拒绝切入 RUN */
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
  * @brief 主动关断电机并复位环路状态（故障优先：不覆盖已锁存的 FAULT 状态）
  * @param m 电机句柄
  */
void Motor_Disable(Motor_t *m)
{
    uint32_t irq = FOC_CritEnter();
    Bsp_PWM_Disable();
    Motor_ResetLoops(m);

    /* 将占空比记录回中到 50% 零电压，方便遥测与调试观察 */
    m->duty_a = 0.5f;
    m->duty_b = 0.5f;
    m->duty_c = 0.5f;

    /* 故障锁存具有最高优先级，普通停机不得清除 FAULT */
    if (m->state != MOTOR_STATE_FAULT)
    {
        m->state = MOTOR_STATE_IDLE;
    }
    FOC_CritExit(irq);
}

/**
  * @brief 故障锁存：立即硬关断功率级、按位累积故障码并清零电流目标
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
  * @brief 清除故障锁存（仅在母线与温度恢复至安全区间后允许回到待命态）
  * @param m 电机句柄
  * @retval true 已处于非故障态或清除成功；false 母线或温度仍不满足安全条件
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
  * @brief 20 kHz FOC 快环入口（每 50 μs 执行一次，20 分频同步驱动 1 kHz 慢环）
  * @param m 电机句柄
  */
void Motor_FastLoop_20kHz(Motor_t *m)
{
    /* 1. 读取传感器物理量（待命与故障态同样刷新，便于 Live Watch 与 VOFA+ 持续观测） */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    m->vbus = Bsp_ADC_GetVbus();
    m->mech_angle = FOC_WrapAngle((float)m->encoder_sign * Bsp_Encoder_GetAngleRad());

    /* 2. 运行态执行 20 kHz 电流环，先写入 CCR1/2/3 以保证在波谷前完成装载 */
    if (m->state == MOTOR_STATE_RUN)
    {
        Motor_RunCurrentLoop(m);
    }

    /* 3. 20 分频同步执行 1 kHz 速度/位置环（同中断串行，无跨中断读写竞态） */
    if (++m->slow_div >= MOTOR_SLOW_DIV)
    {
        m->slow_div = 0U;
        Motor_SlowLoop_1kHz(m);
    }
}

/* 私有函数实现 */

/* 离散 Z 域精确零极点对消整定：
 * 真实离散电感极点 a = exp(-Rs*Ts/L)，期望离散闭环极点 exp(-wc*Ts)，k_ol = 1 - exp(-wc*Ts)；
 * 后向欧拉 PI 零点取 z0 = Kp/(Kp + Ki*Ts) = a，解得 Kp = Rs*a*k_ol/(1-a), Ki = Rs*k_ol/Ts，
 * 避免连续域公式 Kp = wc*L 在高带宽下增益虚高导致的超调与灵敏度恶化 */
static void Motor_CalcCurrentPI(float l_h, float rs_ohm, float bw_hz, float ts_s,
                                float *kp_out, float *ki_out)
{
    float wc = FOC_TWO_PI * bw_hz;
    float a = expf(-rs_ohm * ts_s / l_h);
    float k_ol = 1.0f - expf(-wc * ts_s);

    *kp_out = rs_ohm * a * k_ol / (1.0f - a);
    *ki_out = rs_ohm * k_ol / ts_s;
}

/* 20 kHz 经典 FOC 电流环主流程（严格对应教材 6 步） */
static void Motor_RunCurrentLoop(Motor_t *m)
{
    /* 1. 快速软过流保护：超限立即关管锁存并终止本拍 */
    uint16_t fault = Protect_CheckFast(m->ia, m->ib, m->ic);
    if (fault != FAULT_NONE)
    {
        Motor_Fault(m, fault);
        return;
    }

    /* 2. Clarke 变换（ABC -> αβ）并确定本拍换相电角度 */
    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);

    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        /* 开环强拖不依赖编码器，直接对指令电角速度积分推进电角度 */
        float omega_ol = m->openloop_rpm * (FOC_TWO_PI / 60.0f) * (float)MOTOR_POLE_PAIRS;
        m->elec_angle = FOC_WrapAngle(m->elec_angle + omega_ol * BSP_FAST_LOOP_DT);
    }
    else
    {
        /* 闭环电角度 = 极对数 × 机械角 - 电零位偏移 */
        m->elec_angle = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    }

    /* 3. 正余弦查算（优先硬件 CORDIC）+ Park 变换（αβ -> dq）得到电流反馈 id/iq */
    float sin_t = 0.0f;
    float cos_t = 0.0f;
    FOC_SinCos(m->elec_angle, &sin_t, &cos_t);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &m->id, &m->iq);

    /* 4. 生成基本 dq 电压指令 (ud, uq)，随后挂载电压层补偿（解耦 / 6 次 PIR / 延时超前） */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        m->id_ref = 0.0f;
        m->iq_ref = 0.0f;
        m->ud = 0.0f;
        m->uq = FOC_Clamp(m->openloop_uq, -MOTOR_OPENLOOP_MAX_V, MOTOR_OPENLOOP_MAX_V);
    }
    else
    {
        /* 力矩模式直接追踪用户 target_iq；速度/位置模式追踪 1 kHz 慢环给出的 iq_ref */
        m->id_ref = FOC_Clamp(m->target_id, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
        m->iq_ref = (m->mode == CTRL_MODE_TORQUE)
                    ? FOC_Clamp(m->target_iq, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A)
                    : FOC_Clamp(m->iq_ref, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

        m->ud = PID_Step(&m->pid_id, m->id_ref - m->id, BSP_FAST_LOOP_DT);
        m->uq = PID_Step(&m->pid_iq, m->iq_ref - m->iq, BSP_FAST_LOOP_DT);
    }
    Comp_Voltage(m);

    /* 5. 反 Park（dq -> αβ）+ 七段等效 SVPWM + 占空比层死区补偿 */
    float u_alpha = 0.0f;
    float u_beta = 0.0f;
    FOC_InvPark(m->ud, m->uq, sin_t, cos_t, &u_alpha, &u_beta);

    /* 仅当母线有效且 SVPWM 正常调制时叠加死区，避免改写异常兜底的 0.5 占空比 */
    if (FOC_SVPWM(u_alpha, u_beta, m->vbus, BSP_PWM_DUTY_MARGIN,
                  &m->duty_a, &m->duty_b, &m->duty_c))
    {
        Comp_Duty(m, sin_t, cos_t);
    }

    /* 6. 写入硬件 PWM（BSP 内部自带 NaN/越界安全阀与门控复核） */
    if (!Bsp_PWM_SetDuty(m->duty_a, m->duty_b, m->duty_c))
    {
        Motor_Fault(m, FAULT_PWM_INVALID);
    }
}

/* 1 kHz 外环慢环：位置累计与测速 -> 慢速保护 -> 外环目标 -> 速度 PI -> 刷新快环补偿缓存 */
static void Motor_SlowLoop_1kHz(Motor_t *m)
{
    float angle = m->mech_angle;
    m->temp_c = Bsp_ADC_GetTempC();

    /* 1. 累计多圈机械位置 + 1 kHz 基础差分低通测速（待命态同样更新，支持滑行无扰切入） */
    if (!m->pos_inited)
    {
        m->prev_mech_angle = angle;
        m->pos_inited = true;
    }
    else
    {
        /* 用 WrapPi 处理 0/2π 跨圈跳变，得到单拍真实角位移 */
        float d_mech = FOC_WrapPi(angle - m->prev_mech_angle);
        m->prev_mech_angle = angle;
        m->total_pos += d_mech;

        /* 一阶低通滤除单点差分量化毛刺：alpha = dt / (tau + dt) */
        float raw_rpm = (d_mech / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        m->speed_rpm += alpha * (raw_rpm - m->speed_rpm);
    }

    if (m->state != MOTOR_STATE_RUN)
    {
        /* 非运行态保持板级测速净化历史同步，防止切入 RUN 首拍出现转速尖峰 */
        Comp_SpeedIn(m);
        return;
    }

    /* 2. 慢速物理保护（母线、温度、编码器失联、超速与闭环堵转） */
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
        /* 对目标转速做斜坡限加速度平滑，防止阶跃指令冲击电流环与机械结构 */
        float speed_cmd = FOC_Clamp(m->target_speed, -MOTOR_MAX_SPEED_RPM, MOTOR_MAX_SPEED_RPM);
        m->speed_ref = FOC_RampTo(m->speed_ref, speed_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);
    }
    Comp_SpeedIn(m);

    /* 4. 速度环 PI 生成基本 q 轴电流参考，并挂载慢环输出补偿（齿槽前馈 + 刷新 20 kHz 系数） */
    if (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION)
    {
        m->iq_ref = PID_Step(&m->pid_speed, m->speed_ref - m->speed_rpm, SLOW_LOOP_DT);
    }
    Comp_SpeedOut(m);
}

/* 复位三环积分状态、按当前母线刷新电压限幅并清零电流/电压指令 */
static void Motor_ResetLoops(Motor_t *m)
{
    float vbus = (m->vbus > 5.0f) ? m->vbus : 24.0f;
    float u_lim = FOC_MaxPhaseVolt(vbus, BSP_PWM_DUTY_MARGIN);

    /* 重新对齐电流环电压圆限幅，并将速度环增益恢复为默认中高速基准 */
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
