/**
  * @file calib.c
  * @brief 静态参数一键辨识（电零位 -> Rs -> Ld -> Lq -> 回写并重算电流环 PI）
  */

/* Includes */
#include "calib.h"
#include "motor_config.h"
#include "foc_math.h"
#include "foc_port.h"
#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include <math.h>
#include <string.h>

/* 对外全局变量 */
CalibResult_t calib_res;

/* 私有变量 */
/* 极对数由 MOTOR_POLE_PAIRS 提供，未知时禁止启动辨识。 */
#define CALIB_LS_SIN_OMEGA_TS 0.3090169944f
#define CALIB_STAGE_ZERO_MIN_COHERENCE 0.75f
_Static_assert(LS_PERIOD == 20U, "Update CALIB_LS_SIN_OMEGA_TS for the new period");

static volatile CalibStage_t stage = CALIB_STAGE_IDLE;
static Motor_t *calib_motor = NULL;
static uint32_t rest_cnt = 0U; /* 实验间 0 V 休止倒计时 */
static float u_delay_alpha[2]; /* 2 拍前电压指令（对齐 PWM-to-ADC 延时） */
static float u_delay_beta[2];
static CalibZero_t zero;
static CalibRs_t rs;
static CalibLs_t ls;

/* 私有函数声明 */
static void Calib_Fail(void);
static CalibTick_t Calib_RunZero(float raw_angle, float i_alpha, float i_beta,
                                 float *u_alpha, float *u_beta);
static CalibTick_t Calib_RunRs(float mech, float i_alpha, float u_app_alpha, float *u_alpha);
static CalibTick_t Calib_RunLs(float mech, float i_alpha, float i_beta,
                               float u_app_alpha, float u_app_beta,
                               float *u_alpha, float *u_beta);

/* 对外函数 */

/**
  * @brief 启动静态参数一键辨识（电零位 -> Rs -> Ld -> Lq）
  * @param m 电机句柄
  * @retval true 启动成功；false 状态、保护或硬件条件不满足
  */
bool Calib_StartStatic(Motor_t *m)
{
    if (m == NULL || m->state != MOTOR_STATE_IDLE ||
        m->fault_code != FAULT_NONE || stage != CALIB_STAGE_IDLE)
    {
        return false;
    }

    float vbus = Bsp_ADC_GetVbus();
    float temp_c = Bsp_ADC_GetTempC();
    if (!(vbus >= PROTECT_VBUS_MIN_V && vbus <= PROTECT_VBUS_MAX_V) ||
        !(temp_c <= PROTECT_TEMP_MAX_C) || !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS))
    {
        return false;
    }

    uint32_t irq = FOC_CritEnter();
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE ||
        stage != CALIB_STAGE_IDLE || !Bsp_PWM_Enable())
    {
        FOC_CritExit(irq);
        return false;
    }

    memset(&calib_res, 0, sizeof(calib_res));
    memset(&zero, 0, sizeof(zero));
    memset(u_delay_alpha, 0, sizeof(u_delay_alpha));
    memset(u_delay_beta, 0, sizeof(u_delay_beta));

    zero.sign = 1;
    rest_cnt = 0U;
    calib_res.status = CALIB_STATUS_RUNNING;
    calib_motor = m;
    m->state = MOTOR_STATE_CALIB;
    FOC_DMB();
    stage = CALIB_STAGE_ZERO;
    FOC_CritExit(irq);
    return true;
}

/**
  * @brief 中止当前辨识流程（保留外部已锁存的 FAULT 状态）
  */
void Calib_Abort(void)
{
    uint32_t irq = FOC_CritEnter();
    if (stage != CALIB_STAGE_IDLE)
    {
        Calib_Fail();
    }
    FOC_CritExit(irq);
}

/**
  * @brief 查询辨识是否正在运行
  * @retval true 运行中；false 空闲
  */
bool Calib_IsRunning(void)
{
    return (stage != CALIB_STAGE_IDLE);
}

/**
  * @brief 主循环慢速保护监测（过温与编码器在线检查）
  * @param m 电机句柄
  */
void Calib_Process(Motor_t *m)
{
    if (m == NULL || stage == CALIB_STAGE_IDLE || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    if (stage == CALIB_STAGE_APPLY_PI)
    {
        m->encoder_sign = calib_res.encoder_sign;
        m->elec_zero = calib_res.elec_zero;
        m->rs = calib_res.rs;
        m->ld = calib_res.ld;
        m->lq = calib_res.lq;
        Motor_UpdateCurrentPI(m);

        uint32_t irq = FOC_CritEnter();
        if (stage == CALIB_STAGE_APPLY_PI && m->state == MOTOR_STATE_CALIB)
        {
            m->state = MOTOR_STATE_IDLE;
            calib_motor = NULL;
            calib_res.status = CALIB_STATUS_OK;
            stage = CALIB_STAGE_IDLE;
        }
        FOC_CritExit(irq);
        return;
    }

    m->temp_c = Bsp_ADC_GetTempC();
    if (!(m->temp_c <= PROTECT_TEMP_MAX_C) || !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS))
    {
        Calib_Abort();
    }
}

/**
  * @brief 20 kHz 辨识状态机节拍（由快环中断在 CALIB 态调用）
  * @param m 电机句柄
  */
void Calib_FastTick_20kHz(Motor_t *m)
{
    CalibStage_t cur = stage;
    if (cur == CALIB_STAGE_IDLE || cur == CALIB_STAGE_APPLY_PI || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    /* 1. 采样与快环软保护 */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    m->vbus = Bsp_ADC_GetVbus();
    float raw_angle = Bsp_Encoder_GetAngleRad();

    if (!(fabsf(m->ia) <= CALIB_CURR_LIMIT_A &&
          fabsf(m->ib) <= CALIB_CURR_LIMIT_A &&
          fabsf(m->ic) <= CALIB_CURR_LIMIT_A) ||
        !(m->vbus >= PROTECT_VBUS_MIN_V && m->vbus <= PROTECT_VBUS_MAX_V))
    {
        Calib_Abort();
        return;
    }

    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);

    float mech = (cur != CALIB_STAGE_ZERO)
                 ? FOC_WrapAngle((float)calib_res.encoder_sign * raw_angle)
                 : raw_angle;
    float u_alpha = 0.0f;
    float u_beta = 0.0f;
    CalibTick_t ret = CALIB_TICK_RUN;
    m->mech_angle = mech;

    /* 2. 休止倒计时或执行当前辨识实验 */
    if (rest_cnt > 0U)
    {
        if (--rest_cnt == 0U)
        {
            if (cur == CALIB_STAGE_RS)
            {
                memset(&rs, 0, sizeof(rs));
                rs.start_mech = mech;
            }
            else
            {
                memset(&ls, 0, sizeof(ls));
                ls.is_d = (cur == CALIB_STAGE_LD);
                ls.start_mech = mech;
                float th_e = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * mech - calib_res.elec_zero);
                FOC_SinCos(th_e, &ls.lock_s, &ls.lock_c);
            }
        }
    }
    else if (cur == CALIB_STAGE_ZERO)
    {
        ret = Calib_RunZero(raw_angle, i_alpha, i_beta, &u_alpha, &u_beta);
    }
    else if (cur == CALIB_STAGE_RS)
    {
        float u_app_alpha = 0.45f * u_delay_alpha[0] + 0.55f * u_delay_alpha[1];
        ret = Calib_RunRs(mech, i_alpha, u_app_alpha, &u_alpha);
    }
    else
    {
        /* 2 拍电压指令 0.45/0.55 加权，对齐 PWM-to-ADC 采样延时 */
        float u_app_alpha = 0.45f * u_delay_alpha[0] + 0.55f * u_delay_alpha[1];
        float u_app_beta = 0.45f * u_delay_beta[0] + 0.55f * u_delay_beta[1];
        ret = Calib_RunLs(mech, i_alpha, i_beta, u_app_alpha, u_app_beta, &u_alpha, &u_beta);
    }

    /* 3. SVPWM 调制并原子提交（防止外部故障抢占复活状态） */
    float da = 0.5f;
    float db = 0.5f;
    float dc = 0.5f;
    (void)FOC_SVPWM(u_alpha, u_beta, m->vbus, BSP_PWM_DUTY_MAX - 0.5f, &da, &db, &dc);

    uint32_t irq = FOC_CritEnter();
    if (stage == cur && m->state == MOTOR_STATE_CALIB)
    {
        if (ret == CALIB_TICK_FAIL)
        {
            Calib_Fail();
        }
        else if (ret == CALIB_TICK_DONE && cur == CALIB_STAGE_LQ)
        {
            Bsp_PWM_Disable();
            m->pos_inited = false;
            m->speed_rpm = 0.0f;
            stage = CALIB_STAGE_APPLY_PI;
        }
        else if (!Bsp_PWM_SetDuty(da, db, dc))
        {
            Calib_Fail();
        }
        else
        {
            u_delay_alpha[0] = u_delay_alpha[1];
            u_delay_beta[0] = u_delay_beta[1];
            u_delay_alpha[1] = u_alpha;
            u_delay_beta[1] = u_beta;

            if (ret == CALIB_TICK_DONE)
            {
                stage = (CalibStage_t)((uint8_t)cur + 1U);
                rest_cnt = CALIB_REST_TICKS;
            }
        }
    }
    FOC_CritExit(irq);
}

/* 私有函数实现 */

/* 实验 1：双向电零位与编码器方向辨识 */
static CalibTick_t Calib_RunZero(float raw_angle, float i_alpha, float i_beta,
                                 float *u_alpha, float *u_beta)
{
    float theta = 0.0f;

    switch (zero.step)
    {
        case ZERO_PREPULL:
            theta = FOC_HALF_PI;
            if (++zero.tick >= 4000U)
            {
                zero.tick = 0U;
                zero.step = ZERO_ALIGN;
            }
            break;

        case ZERO_ALIGN:
            if (++zero.tick >= 8000U)
            {
                zero.start_raw = raw_angle;
                zero.tick = 0U;
                zero.step = ZERO_FWD;
            }
            break;

        case ZERO_FWD:
            theta = FOC_WrapAngle(FOC_TWO_PI * ((float)zero.tick / (float)ZERO_CYC_TICKS));
            if (zero.tick == (ZERO_CYC_TICKS / 4U))
            {
                float d_angle = FOC_WrapPi(raw_angle - zero.start_raw);
                if (fabsf(d_angle) < 0.03f)
                {
                    return CALIB_TICK_FAIL;
                }
                zero.sign = (d_angle > 0.0f) ? 1 : -1;
            }
            if (zero.tick >= ZERO_CYC_TICKS)
            {
                float diff = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * FOC_WrapAngle((float)zero.sign * raw_angle) - theta);
                float ds = 0.0f;
                float dc = 0.0f;
                FOC_SinCos(diff, &ds, &dc);
                zero.fwd_cos += dc;
                zero.fwd_sin += ds;
            }
            if (++zero.tick >= ZERO_SWEEP_TICKS)
            {
                zero.tick = 0U;
                zero.step = ZERO_PAUSE;
            }
            break;

        case ZERO_PAUSE:
            if (++zero.tick >= 4000U)
            {
                zero.tick = 0U;
                zero.step = ZERO_BWD;
            }
            break;

        case ZERO_BWD:
            theta = FOC_WrapAngle(FOC_TWO_PI * ((float)(ZERO_SWEEP_TICKS - zero.tick) / (float)ZERO_CYC_TICKS));
            if (zero.tick >= ZERO_CYC_TICKS)
            {
                float diff = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * FOC_WrapAngle((float)zero.sign * raw_angle) - theta);
                float ds = 0.0f;
                float dc = 0.0f;
                FOC_SinCos(diff, &ds, &dc);
                zero.bwd_cos += dc;
                zero.bwd_sin += ds;
            }
            if (++zero.tick >= ZERO_SWEEP_TICKS)
            {
                float min_norm = CALIB_STAGE_ZERO_MIN_COHERENCE * (float)(ZERO_SWEEP_TICKS - ZERO_CYC_TICKS);
                float min_energy = min_norm * min_norm;
                float fwd_energy = zero.fwd_cos * zero.fwd_cos + zero.fwd_sin * zero.fwd_sin;
                float bwd_energy = zero.bwd_cos * zero.bwd_cos + zero.bwd_sin * zero.bwd_sin;
                if (!(fwd_energy >= min_energy && bwd_energy >= min_energy))
                {
                    return CALIB_TICK_FAIL;
                }
                float z_fwd = FOC_WrapAngle(atan2f(zero.fwd_sin, zero.fwd_cos));
                float z_bwd = FOC_WrapAngle(atan2f(zero.bwd_sin, zero.bwd_cos));
                calib_res.encoder_sign = zero.sign;
                calib_res.elec_zero = FOC_WrapAngle(z_bwd + 0.5f * FOC_WrapPi(z_fwd - z_bwd));
                zero.tick = 0U;
                zero.step = ZERO_HOLD;
            }
            break;

        default: /* ZERO_HOLD */
            if (++zero.tick >= 6000U)
            {
                return CALIB_TICK_DONE;
            }
            break;
    }

    float s = 0.0f;
    float c = 0.0f;
    float id = 0.0f;
    float iq = 0.0f;
    FOC_SinCos(theta, &s, &c);
    FOC_Park(i_alpha, i_beta, s, c, &id, &iq);

    float tgt_i = (zero.step == ZERO_PREPULL)
                  ? (ZERO_CURR_A * fminf(1.0f, (float)zero.tick / 2000.0f))
                  : ZERO_CURR_A;
    zero.v_out = FOC_Clamp(zero.v_out + (tgt_i - id) * 10.0f * BSP_FAST_LOOP_DT,
                           0.0f, ZERO_MAX_VOLT_V);
    *u_alpha = zero.v_out * c;
    *u_beta = zero.v_out * s;
    return CALIB_TICK_RUN;
}

/* 实验 2：双档差分相电阻 Rs = (U2 - U1) / (I2 - I1) */
static CalibTick_t Calib_RunRs(float mech, float i_alpha, float u_app_alpha, float *u_alpha)
{
    if (fabsf(FOC_WrapPi(mech - rs.start_mech)) > CALIB_MAX_MOVE_RAD)
    {
        return CALIB_TICK_FAIL;
    }

    if (rs.step == RS_RAMP)
    {
        float tgt_i = (rs.level == 0U) ? RS_I1_A : RS_I2_A;
        if (i_alpha < tgt_i)
        {
            rs.v_cmd += 2.0f * BSP_FAST_LOOP_DT;
        }
        if (rs.v_cmd > RS_MAX_VOLT_V || ++rs.tick > 40000U)
        {
            return CALIB_TICK_FAIL;
        }
        if (i_alpha >= tgt_i)
        {
            rs.tick = 0U;
            rs.step = RS_WAIT;
        }
    }
    else if (rs.step == RS_WAIT)
    {
        if (++rs.tick >= 2000U)
        {
            rs.tick = 0U;
            rs.sum_i = 0.0f;
            rs.sum_v = 0.0f;
            rs.step = RS_AVG;
        }
    }
    else /* RS_AVG */
    {
        rs.sum_i += i_alpha;
        rs.sum_v += u_app_alpha;
        if (++rs.tick >= 512U)
        {
            float i_avg = rs.sum_i / 512.0f;
            float v_avg = rs.sum_v / 512.0f;
            if (rs.level == 0U)
            {
                rs.i1 = i_avg;
                rs.v1 = v_avg;
                rs.level = 1U;
                rs.tick = 0U;
                rs.step = RS_RAMP;
            }
            else
            {
                float di = i_avg - rs.i1;
                float rs_ohm = (di > 0.05f) ? ((v_avg - rs.v1) / di) : -1.0f;
                if (!(rs_ohm >= 0.02f && rs_ohm <= 5.0f))
                {
                    return CALIB_TICK_FAIL;
                }
                calib_res.rs = rs_ohm;
                return CALIB_TICK_DONE;
            }
        }
    }

    *u_alpha = rs.v_cmd;
    return CALIB_TICK_RUN;
}

/* 实验 3：1 kHz 方波基波复阻抗与 ZOH 离散模型辨识 Ld / Lq */
static CalibTick_t Calib_RunLs(float mech, float i_alpha, float i_beta,
                               float u_app_alpha, float u_app_beta,
                               float *u_alpha, float *u_beta)
{
    if (fabsf(FOC_WrapPi(mech - ls.start_mech)) > CALIB_MAX_MOVE_RAD)
    {
        return CALIB_TICK_FAIL;
    }

    float id = 0.0f;
    float iq = 0.0f;
    float ud = 0.0f;
    float uq = 0.0f;
    FOC_Park(i_alpha, i_beta, ls.lock_s, ls.lock_c, &id, &iq);
    FOC_Park(u_app_alpha, u_app_beta, ls.lock_s, ls.lock_c, &ud, &uq);

    if (ls.tick >= LS_WARM_TICKS)
    {
        float s = 0.0f;
        float c = 0.0f;
        FOC_SinCos(FOC_TWO_PI * (float)(ls.tick % LS_PERIOD) / (float)LS_PERIOD, &s, &c);
        float u = ls.is_d ? ud : uq;
        float i = ls.is_d ? id : iq;
        ls.u_re += u * c;
        ls.u_im -= u * s;
        ls.i_re += i * c;
        ls.i_im -= i * s;
    }

    float u_sq = ((ls.tick % LS_PERIOD) < (LS_PERIOD / 2U)) ? LS_VOLT_V : -LS_VOLT_V;
    if (++ls.tick >= (LS_WARM_TICKS + LS_FIT_TICKS))
    {
        float i_mag2 = ls.i_re * ls.i_re + ls.i_im * ls.i_im;
        if (!(i_mag2 >= 1.0f))
        {
            return CALIB_TICK_FAIL;
        }
        float x_ac = (ls.u_im * ls.i_re - ls.u_re * ls.i_im) / i_mag2;
        float decay = x_ac / (x_ac + calib_res.rs * CALIB_LS_SIN_OMEGA_TS);
        if (!(decay > 0.0f && decay < 1.0f))
        {
            return CALIB_TICK_FAIL;
        }
        float l_h = -calib_res.rs * BSP_FAST_LOOP_DT / logf(decay);
        if (!(l_h >= 5.0e-6f && l_h <= 20.0e-3f))
        {
            return CALIB_TICK_FAIL;
        }

        if (ls.is_d)
        {
            calib_res.ld = l_h;
        }
        else
        {
            calib_res.lq = l_h;
        }
        return CALIB_TICK_DONE;
    }

    FOC_InvPark(ls.is_d ? u_sq : 0.0f, ls.is_d ? 0.0f : u_sq,
                ls.lock_s, ls.lock_c, u_alpha, u_beta);
    return CALIB_TICK_RUN;
}

/* 失败收尾（临界区内调用）：关管、记阶段、不覆盖外部 FAULT */
static void Calib_Fail(void)
{
    Bsp_PWM_Disable();
    calib_res.fail_phase = (uint8_t)stage;
    calib_res.status = CALIB_STATUS_ERR;
    if (calib_motor != NULL && calib_motor->state == MOTOR_STATE_CALIB)
    {
        calib_motor->state = MOTOR_STATE_IDLE;
    }
    calib_motor = NULL;
    FOC_DMB();
    stage = CALIB_STAGE_IDLE;
}
