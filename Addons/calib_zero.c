#include "calib_zero.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>

#if ENABLE_CALIB_ZERO

static volatile CalibStatus_t calib_status = CALIB_IDLE;
static volatile float         est_pole_pairs = 0.0f;

static CalibStep_t step;
static uint32_t    tick;
static bool        angle_inited;
static float       prev_raw;
static float       unwrapped_raw;   // 连续解绕的原始机械角，彻底避免跨 0/2π 跳变
static float       pos_start;
static float       sum_pos;
static float       pos_fwd;
static int8_t      detected_sign;
static float calib_v;

static float WrapPi(float d)
{
    if (d >  FOC_PI) d -= FOC_TWO_PI;
    if (d < -FOC_PI) d += FOC_TWO_PI;
    return d;
}

void CalibZero_Start(void)
{
    step           = STEP_ALIGN;
    tick           = 0U;
    angle_inited   = false;
    prev_raw       = 0.0f;
    unwrapped_raw  = 0.0f;
    pos_start      = 0.0f;
    sum_pos        = 0.0f;
    pos_fwd        = 0.0f;
    detected_sign  = 1;
    est_pole_pairs = 0.0f;
    calib_v        = 0.0f;
    calib_status   = CALIB_RUNNING;
}

bool CalibZero_FastTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta)
{
    *u_alpha = 0.0f;
    *u_beta  = 0.0f;

    // 1. 维护连续无回绕的编码器机械角
    if (!angle_inited)
    {
        prev_raw      = raw_angle;
        unwrapped_raw = raw_angle;
        angle_inited  = true;
    }
    else
    {
        unwrapped_raw += WrapPi(raw_angle - prev_raw);
        prev_raw       = raw_angle;
    }

    float elec_theta = 0.0f;
    // 2. 五步线性状态机
    switch (step)
    {
    case STEP_ALIGN:
        // 前 50ms 线性升压软吸合，防止机械猛撞
        elec_theta = 0.0f;
        if (++tick >= CALIB_ALIGN_TICKS)
        {
            pos_start = unwrapped_raw;
            tick = 0U;
            step = STEP_SWEEP_FWD;
        }
        break;

    case STEP_SWEEP_FWD:
        elec_theta = FOC_TWO_PI * ((float)tick / (float)CALIB_SWEEP_TICKS);
        if (++tick >= CALIB_SWEEP_TICKS)
        {
            tick = 0U;
            sum_pos = 0.0f;
            step = STEP_HOLD_FWD;
        }
        break;

    case STEP_HOLD_FWD:
        elec_theta = FOC_TWO_PI;
        if (tick >= (CALIB_HOLD_TICKS - CALIB_SAMPLE_TICKS))
            sum_pos += unwrapped_raw;

        if (++tick >= CALIB_HOLD_TICKS)
        {
            pos_fwd = sum_pos / (float)CALIB_SAMPLE_TICKS;
            float travel = pos_fwd - pos_start;

            // 校验转子是否真正跟转，且实测极对数与配置一致（±0.35 容差）
            if (fabsf(travel) < 0.05f)
            {
                calib_status = CALIB_FAILED;
                return false;
            }
            est_pole_pairs = FOC_TWO_PI / fabsf(travel);
            if (fabsf(est_pole_pairs - (float)MOTOR_POLE_PAIRS) > 0.35f)
            {
                calib_status = CALIB_FAILED;
                return false;
            }
            detected_sign = (travel > 0.0f) ? 1 : -1;

            tick = 0U;
            step = STEP_SWEEP_BWD;
        }
        break;

    case STEP_SWEEP_BWD:
        elec_theta = FOC_TWO_PI * (1.0f - (float)tick / (float)CALIB_SWEEP_TICKS);
        if (++tick >= CALIB_SWEEP_TICKS)
        {
            tick = 0U;
            sum_pos = 0.0f;
            step = STEP_HOLD_BWD;
        }
        break;

    case STEP_HOLD_BWD:
        elec_theta = 0.0f;
        if (tick >= (CALIB_HOLD_TICKS - CALIB_SAMPLE_TICKS))
            sum_pos += unwrapped_raw;

        if (++tick >= CALIB_HOLD_TICKS)
        {
            float pos_bwd = sum_pos / (float)CALIB_SAMPLE_TICKS;

            // 往返两端的连续电角度取中点，消除静摩擦滞回且无 0/2π 跨缝跳变
            float scale = (float)MOTOR_POLE_PAIRS * (float)detected_sign;
            float e_fwd = scale * pos_fwd - FOC_TWO_PI;
            float e_bwd = scale * pos_bwd;

            m->encoder_sign = detected_sign;
            m->elec_zero    = FOC_WrapAngle(0.5f * (e_fwd + e_bwd));
            calib_status    = CALIB_OK;
            return false;
        }
        break;
    }

    // 3. 在目标电角度上做简易稳流：自动抵消死区压降，换不同阻值电机都安全
    float sin_t, cos_t;
    FOC_SinCos(FOC_WrapAngle(elec_theta), &sin_t, &cos_t);

    float i_alpha, i_beta, i_d, i_q;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &i_d, &i_q);

    // 起始 100ms 电流软起，之后稳在 CALIB_CURRENT_A
    float target_i = (step == STEP_ALIGN) ? CALIB_CURRENT_A * fminf(1.0f, (float)tick / 2000.0f) : CALIB_CURRENT_A;
    calib_v += (target_i - i_d) * 10.0f * FAST_LOOP_DT;
    if (calib_v < 0.0f)             calib_v = 0.0f;
    if (calib_v > CALIB_MAX_VOLT_V) calib_v = CALIB_MAX_VOLT_V;

    *u_alpha = calib_v * cos_t;
    *u_beta  = calib_v * sin_t;
    return true;
}

CalibStatus_t CalibZero_GetStatus(void)
{
    return calib_status;
}

float CalibZero_GetEstPolePairs(void)
{
    return est_pole_pairs;
}

#endif /* ENABLE_CALIB_ZERO */