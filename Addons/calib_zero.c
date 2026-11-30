/**
  ******************************************************************************
  * @file    calib_zero.c
  * @brief   电角度零位校准模块实现。
  *          校准流程（六阶段状态机，20kHz 中断驱动）：
  *           + 阶段0：90° 电角度软起预牵引，打破 180° 不稳定死点
  *           + 阶段1：0° 电角度对齐并采样起始平均位置
  *           + 阶段2：正向匀速扫角 0 → 2π
  *           + 阶段3：正向终点保持，采样平均位置并做线性化极对数与方向校验
  *           + 阶段4：反向匀速扫角 2π → 0
  *           + 阶段5：反向终点保持，双向取中计算最终电零位
  * @note    校准期间由本模块自带积分电流环控制 d 轴电流恒定，
  *          保证拖动力矩稳定；结果写入 m->elec_zero 与 m->encoder_sign。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "calib_zero.h"
#include "motor_config.h"
#include "foc_math.h"
#include "comp_motor.h"
#include <math.h>

#if ENABLE_CALIB_ZERO

/* Private define ------------------------------------------------------------*/
#define CALIB_PRE_ALIGN_TICKS 4000U /*!< 90°电角度预牵引时长：200ms，破除 180° 死点 */

/* Private typedef -----------------------------------------------------------*/
/**
  * @brief 校准内部状态机阶段定义
  */
typedef enum
{
    STEP_PRE_ALIGN = 0, /*!< 阶段0：90°电角度软起预牵引，避免起始踩在 180° 死点卡死 */
    STEP_ALIGN, /*!< 阶段1：0°电角度对齐，末段 100ms 采样起始平均位置 */
    STEP_SWEEP_FWD, /*!< 阶段2：正向匀速扫角，旋转 1 个完整电周期(0→2π) */
    STEP_HOLD_FWD, /*!< 阶段3：正向终点保持静止，采样平均位置并校验极对数 */
    STEP_SWEEP_BWD, /*!< 阶段4：反向匀速扫角，旋转 1 个电周期(2π→0) */
    STEP_HOLD_BWD /*!< 阶段5：反向终点保持静止，双向取中计算最终零位 */
} CalibStep_t;

/* Private variables ---------------------------------------------------------*/
static volatile CalibStatus_t calib_status = CALIB_IDLE; /*!< 校准整体状态（volatile 保证中断与主循环可见） */
static volatile float est_pole_pairs = 0.0f; /*!< 校准过程估算的极对数 */

static CalibStep_t step; /*!< 当前校准阶段 */
static uint32_t tick; /*!< 单阶段计时 tick */
static bool angle_inited; /*!< 角度解绕初始化标志 */
static float prev_raw; /*!< 上一拍原始机械角度 */
static float unwrapped_raw; /*!< 解绕后的连续机械角度（无 0/2π 跳变） */
static float pos_start; /*!< 对齐阶段末段平均起始位置 */
static float sum_pos; /*!< 稳态位置累加和，用于求均值 */
static float pos_fwd; /*!< 正向终点平均位置 */
static float calib_v; /*!< 校准电压幅值（电流调节输出） */
static int8_t detected_sign; /*!< 检测得到的编码器方向系数 */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  启动电零位校准：复位全部内部状态并进入 90° 预牵引阶段。
  * @param  m 电机结构体指针
  * @retval true  启动成功
  * @retval false 入参为空指针，启动失败
  */
bool CalibZero_Start(Motor_t *m)
{
    if (!m)
    {
        return false;
    }

    step = STEP_PRE_ALIGN;
    tick = 0U;
    angle_inited = false;
    prev_raw = 0.0f;
    unwrapped_raw = 0.0f;
    pos_start = 0.0f;
    sum_pos = 0.0f;
    pos_fwd = 0.0f;
    detected_sign = 1;
    est_pole_pairs = 0.0f;
    calib_v = 0.0f;

    calib_status = CALIB_RUNNING;
    return true;
}

/**
  * @brief  中止当前零位校准，复位内部状态。
  * @param  m 电机结构体指针（当前未使用，保留接口一致性）
  * @retval None
  */
void CalibZero_Abort(Motor_t *m)
{
    (void)m;

    step = STEP_PRE_ALIGN;
    if (calib_status == CALIB_RUNNING)
    {
        calib_status = CALIB_IDLE;
    }
}

/**
  * @brief  零位校准高速步进：解绕机械角、推进六阶段状态机、
  *         经电流调节输出 αβ 轴电压指令。
  * @note   20kHz 中断调用，位于电流闭环输出之前。
  * @param  m 电机结构体指针
  * @param  raw_angle 原始编码器机械角度 (rad)
  * @param  u_alpha 输出：α 轴电压指令 (V)
  * @param  u_beta 输出：β 轴电压指令 (V)
  * @retval true  校准进行中，输出电压有效
  * @retval false 校准结束（成功或失败），输出为零
  */
bool CalibZero_FastTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta)
{
    float elec_theta = 0.0f;
    float sin_t, cos_t, i_alpha, i_beta, i_d, i_q;
    float target_i;

    *u_alpha = 0.0f;
    *u_beta = 0.0f;

    /* 1. 原始机械角度解绕：得到连续无跳变的位置值 */
    if (!angle_inited)
    {
        prev_raw = raw_angle;
        unwrapped_raw = raw_angle;
        angle_inited = true;
    }
    else
    {
        unwrapped_raw += FOC_WrapPi(raw_angle - prev_raw);
        prev_raw = raw_angle;
    }

    /* 2. 状态机：分阶段执行校准流程 */
    switch (step)
    {
        /* ---------- 阶段0：90°电角度软起预牵引，打破 180° 死点 ---------- */
        case STEP_PRE_ALIGN:
            elec_theta = FOC_HALF_PI;

            if (++tick >= CALIB_PRE_ALIGN_TICKS)
            {
                tick = 0U;
                sum_pos = 0.0f;
                step = STEP_ALIGN;
            }
            break;

        /* ---------- 阶段1：0°电角度对齐与起始位置稳态采样 ---------- */
        case STEP_ALIGN:
            elec_theta = 0.0f;

            /* 对齐阶段最后 100ms 累加平均，替代单拍采样 */
            if (tick >= (CALIB_ALIGN_TICKS - CALIB_SAMPLE_TICKS))
            {
                sum_pos += unwrapped_raw;
            }

            if (++tick >= CALIB_ALIGN_TICKS)
            {
                pos_start = sum_pos / (float)CALIB_SAMPLE_TICKS;
                tick = 0U;
                step = STEP_SWEEP_FWD;
            }
            break;

        /* ---------- 阶段2：正向匀速扫角（0 → 2π 电角度） ---------- */
        case STEP_SWEEP_FWD:
            elec_theta = FOC_TWO_PI * ((float)tick / (float)CALIB_SWEEP_TICKS);

            if (++tick >= CALIB_SWEEP_TICKS)
            {
                tick = 0U;
                sum_pos = 0.0f;
                step = STEP_HOLD_FWD;
            }
            break;

        /* ---------- 阶段3：正向终点保持、采样与线性化极对数校验 ---------- */
        case STEP_HOLD_FWD:
            elec_theta = FOC_TWO_PI;

            if (tick >= (CALIB_HOLD_TICKS - CALIB_SAMPLE_TICKS))
            {
                sum_pos += unwrapped_raw;
            }

            if (++tick >= CALIB_HOLD_TICKS)
            {
                pos_fwd = sum_pos / (float)CALIB_SAMPLE_TICKS;
                float travel_raw = pos_fwd - pos_start;

                /* 行程过小校验：转子未正常转动，校准失败 */
                if (fabsf(travel_raw) < 0.05f)
                {
                    calib_status = CALIB_ERR;
                    return false;
                }

                /* 检测编码器方向：行程为正则方向一致，否则相反 */
                detected_sign = (travel_raw > 0.0f) ? 1 : -1;

                /* 扣除起止点编码器周期误差，消除 1+2 阶非线性对单电周期极对数估算的干扰 */
                float s_start = FOC_WrapAngle((float)detected_sign * pos_start);
                float s_fwd = FOC_WrapAngle((float)detected_sign * pos_fwd);
                float lin_corr_start = FOC_WrapPi(CompMotor_LinearizeAngle(s_start) - s_start);
                float lin_corr_fwd = FOC_WrapPi(CompMotor_LinearizeAngle(s_fwd) - s_fwd);
                float travel = fabsf(travel_raw) + (lin_corr_fwd - lin_corr_start);

                if (travel < 0.05f)
                {
                    calib_status = CALIB_ERR;
                    return false;
                }

                est_pole_pairs = FOC_TWO_PI / travel;
                if (fabsf(est_pole_pairs - (float)MOTOR_POLE_PAIRS) > 0.35f)
                {
                    calib_status = CALIB_ERR;
                    return false;
                }

                tick = 0U;
                step = STEP_SWEEP_BWD;
            }
            break;

        /* ---------- 阶段4：反向匀速扫角（2π → 0 电角度） ---------- */
        case STEP_SWEEP_BWD:
            elec_theta = FOC_TWO_PI * (1.0f - (float)tick / (float)CALIB_SWEEP_TICKS);

            if (++tick >= CALIB_SWEEP_TICKS)
            {
                tick = 0U;
                sum_pos = 0.0f;
                step = STEP_HOLD_BWD;
            }
            break;

        /* ---------- 阶段5：反向终点保持、采样与最终计算 ---------- */
        case STEP_HOLD_BWD:
            elec_theta = 0.0f;

            if (tick >= (CALIB_HOLD_TICKS - CALIB_SAMPLE_TICKS))
            {
                sum_pos += unwrapped_raw;
            }

            if (++tick >= CALIB_HOLD_TICKS)
            {
                float pos_bwd = sum_pos / (float)CALIB_SAMPLE_TICKS;

                float a_fwd = CompMotor_LinearizeAngle(FOC_WrapAngle((float)detected_sign * pos_fwd));
                float a_bwd = CompMotor_LinearizeAngle(FOC_WrapAngle((float)detected_sign * pos_bwd));

                float z_fwd = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * a_fwd);
                float z_bwd = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * a_bwd);

                m->encoder_sign = detected_sign;
                m->elec_zero = FOC_WrapAngle(z_bwd + 0.5f * FOC_WrapPi(z_fwd - z_bwd));

                /* 按新方向系数与线性化立即刷新机械角，保证校准结束后角度口径一致 */
                m->mech_angle = CompMotor_LinearizeAngle(FOC_WrapAngle((float)detected_sign * raw_angle));

                calib_status = CALIB_OK;
                return false;
            }
            break;
    }

    /* 3. 积分电流调节：控制 d 轴电流恒定，保证拖动力矩稳定 */
    FOC_SinCos(FOC_WrapAngle(elec_theta), &sin_t, &cos_t);
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);
    FOC_Park(i_alpha, i_beta, sin_t, cos_t, &i_d, &i_q);

    /* 目标电流：预牵引前 100ms 软起，其余阶段保持恒定 */
    target_i = (step == STEP_PRE_ALIGN) ? CALIB_CURRENT_A * fminf(1.0f, (float)tick / 2000.0f) : CALIB_CURRENT_A;
    calib_v = FOC_Clamp(calib_v + (target_i - i_d) * 10.0f * FAST_LOOP_DT, 0.0f, CALIB_MAX_VOLT_V);

    /* 4. 输出 αβ 轴电压 */
    *u_alpha = calib_v * cos_t;
    *u_beta = calib_v * sin_t;

    return true;
}

/**
  * @brief  获取当前零位校准状态。
  * @retval 校准状态（空闲/运行中/成功/失败）
  */
CalibStatus_t CalibZero_GetStatus(void)
{
    return calib_status;
}

/**
  * @brief  获取校准过程中估算的极对数。
  * @retval 估算极对数，用于验证电机极对数是否匹配
  */
float CalibZero_GetEstPolePairs(void)
{
    return est_pole_pairs;
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：启动校准直接返回失败。
  */
bool CalibZero_Start(Motor_t *m)
{
    (void)m;
    return false;
}

/**
  * @brief 功能禁用：中止校准为空操作。
  */
void CalibZero_Abort(Motor_t *m)
{
    (void)m;
}

/**
  * @brief 功能禁用：高速步进输出零电压并返回结束。
  */
bool CalibZero_FastTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta)
{
    (void)m;
    (void)raw_angle;
    *u_alpha = 0.0f;
    *u_beta = 0.0f;
    return false;
}

/**
  * @brief 功能禁用：状态恒为空闲。
  */
CalibStatus_t CalibZero_GetStatus(void)
{
    return CALIB_IDLE;
}

/**
  * @brief 功能禁用：估算极对数恒为零。
  */
float CalibZero_GetEstPolePairs(void)
{
    return 0.0f;
}

#endif /* ENABLE_CALIB_ZERO */