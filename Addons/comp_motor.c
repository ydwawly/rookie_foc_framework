/**
  ******************************************************************************
  * @file    comp_motor.c
  * @brief   电机补偿模块实现（三个独立补偿槽位）。
  *          槽位 1：编码器 1+2 阶谐波线性化，谐波参数初始化时预计算；
  *          槽位 2：测速高阶谐波修正，按转速区间平滑淡入；
  *          槽位 3：库仑摩擦 + 齿槽转矩查表前馈（带速度超前角）。
  * @note    各槽位由 motor_config.h 开关独立控制，关闭时零开销。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "comp_motor.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>

/* Private variables ---------------------------------------------------------*/
/* 补偿槽位 1：编码器 1+2 阶谐波线性化参数 */
#if ENABLE_ENC_LINEARIZE
/* 1 次谐波（偏心误差）参数：幅值、余弦分量、负正弦分量（预计算相位） */
static float h1_amp_rad, h1_cos, h1_msin;
/* 2 次谐波（椭圆度误差）参数：幅值、余弦分量、负正弦分量 */
static float h2_amp_rad, h2_cos, h2_msin;
#endif

/* 补偿槽位 2：高阶测速谐波修正状态 */
#if ENABLE_SPEED_HARM_COMP
static float spd_prev_angle = 0.0f; /*!< 上一帧修正后的机械角度 */
static float spd_corr_rpm = 0.0f; /*!< 修正后的滤波转速 */
static bool spd_has_angle = false; /*!< 是否已建立差分历史 */
#endif

/* Private functions ---------------------------------------------------------*/
/* 补偿槽位 3：齿槽转矩查表（外部数组槽） */
#if ENABLE_COGGING_COMP && ENABLE_COGGING_LUT
/* 引入外部离线标定的齿槽转矩查表数组，定义在 cogging_table.h 中 */
#include "cogging_table.h"

/**
  * @brief  齿槽转矩查表：线性插值获取对应角度的前馈电流。
  * @param  angle_rad 机械角度 (rad)
  * @retval 齿槽补偿 q 轴前馈电流 (A)
  * @note   表项对应角度箱中心，索引减 0.5 实现相位对齐
  */
static float LookupCogging(float angle_rad)
{
    /* 角度转换为浮点索引，减 0.5 对齐表项中心点 */
    float idx = angle_rad * ((float)COMP_COGGING_LUT_SIZE * FOC_INV_TWO_PI) - 0.5f;

    /* 负索引环形修正 */
    if (idx < 0.0f)
    {
        idx += (float)COMP_COGGING_LUT_SIZE;
    }

    /* 取左右两个相邻表项索引，环形取模 */
    uint32_t base = (uint32_t)idx;
    uint32_t left = base % COMP_COGGING_LUT_SIZE;
    uint32_t right = (base + 1U) % COMP_COGGING_LUT_SIZE;
    float frac = idx - (float)base;

    /* 线性插值输出补偿电流 */
    return cogging_lut[left] + frac * (cogging_lut[right] - cogging_lut[left]);
}
#endif

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  预计算谐波补偿系数并复位内部滤波状态（在 Motor_Init 时调用一次）。
  * @retval None
  */
void CompMotor_Init(void)
{
#if ENABLE_ENC_LINEARIZE
    const float deg2rad = FOC_PI / 180.0f;

    /* 预计算 1 次谐波参数：幅值转弧度，相位拆分为正余弦分量，避免运行时反复算三角函数 */
    h1_amp_rad = COMP_ENC_H1_AMP_DEG * deg2rad;
    h1_cos = cosf(COMP_ENC_H1_PHASE_DEG * deg2rad);
    h1_msin = -sinf(COMP_ENC_H1_PHASE_DEG * deg2rad);

    /* 预计算 2 次谐波参数 */
    h2_amp_rad = COMP_ENC_H2_AMP_DEG * deg2rad;
    h2_cos = cosf(COMP_ENC_H2_PHASE_DEG * deg2rad);
    h2_msin = -sinf(COMP_ENC_H2_PHASE_DEG * deg2rad);
#endif

    /* 复位所有运行状态 */
    CompMotor_Reset();
}

/**
  * @brief  复位测速修正支路的历史状态（停机或重新使能时调用）。
  * @retval None
  */
void CompMotor_Reset(void)
{
#if ENABLE_SPEED_HARM_COMP
    spd_prev_angle = 0.0f;
    spd_corr_rpm = 0.0f;
    spd_has_angle = false;
#endif
}

/**
  * @brief  [槽位 1 · 20kHz] 编码器 1+2 阶周期误差线性化。
  * @param  mech_angle 已统一方向的单圈机械角 [0, 2π) (rad)
  * @retval 扣除谐波误差后的单圈机械角 [0, 2π) (rad)
  * @note   用于补偿编码器安装偏心、椭圆度带来的周期性角度误差
  */
float CompMotor_LinearizeAngle(float mech_angle)
{
#if ENABLE_ENC_LINEARIZE
    /* 1 次谐波正余弦 */
    float s1, c1;
    FOC_SinCos(mech_angle, &s1, &c1);

    /* 三角恒等式计算 2 次谐波正余弦，避免二次三角函数调用 */
    float c2 = c1 * c1 - s1 * s1;
    float s2 = 2.0f * s1 * c1;

    /* 合成 1 阶 + 2 阶角度误差，原始角度减去误差后规约输出 */
    float err = h1_amp_rad * (h1_cos * c1 + h1_msin * s1) + h2_amp_rad * (h2_cos * c2 + h2_msin * s2);
    return FOC_WrapAngle(mech_angle - err);
#else
    return mech_angle;
#endif
}

/**
  * @brief  [槽位 2 · 1kHz] 测速专用高阶谐波修正（如 36 阶误差）。
  * @param  mech_angle 当前单圈机械角 (rad)
  * @param  base_rpm 基础低通速度 (rpm)
  * @param  target_rpm 目标转速 (rpm)，用于按速度区间平滑淡入权重
  * @retval 送给速度环 PI 的反馈转速 (rpm)
  * @note   仅用于速度环反馈，不影响电流环换相角度
  */
float CompMotor_FilterSpeed(float mech_angle, float base_rpm, float target_rpm)
{
#if ENABLE_SPEED_HARM_COMP
    /* 计算修正权重：转速区间内线性淡入，低速全关、高速全开 */
    float weight = FOC_Clamp((fabsf(target_rpm) - COMP_SPD_FADE_START_RPM) / (COMP_SPD_FADE_END_RPM - COMP_SPD_FADE_START_RPM), 0.0f, 1.0f);

    /* 速度相关相位超前：补偿系统延迟，保证修正量与误差同相位 */
    float omega = base_rpm * (FOC_TWO_PI / 60.0f);
    float ang = mech_angle + omega * COMP_SPD_HARM_OFFSET_S;

    /* 计算指定阶次的谐波角度误差，原始角度扣除误差得到修正角度 */
    float err = weight * COMP_SPD_HARM_AMP_RAD * cosf(COMP_SPD_HARM_ORDER * ang + COMP_SPD_HARM_PHASE_RAD);
    float corr_a = mech_angle - err;

    /* 首次运行初始化，避免首次差分跳变 */
    if (!spd_has_angle)
    {
        spd_corr_rpm = base_rpm;
        spd_has_angle = true;
    }
    else
    {
        /* 跨圈安全差分测速 */
        float delta = FOC_WrapPi(corr_a - spd_prev_angle);
        float rpm = (delta / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);

        /* 一阶低通滤波，平滑测速噪声 */
        float alpha = SLOW_LOOP_DT / (SPEED_LPF_TAU_S + SLOW_LOOP_DT);
        spd_corr_rpm += alpha * (rpm - spd_corr_rpm);
    }
    spd_prev_angle = corr_a;

    return spd_corr_rpm;
#else
    (void)mech_angle;
    (void)target_rpm;
    return base_rpm;
#endif
}

/**
  * @brief  [槽位 3 · 1kHz] 速度/位置环电流前馈（库仑摩擦 + 齿槽转矩查表）。
  * @param  m 电机结构体指针（只读）
  * @retval 叠加到速度环 PI 输出上的前馈电流 iq_ff (A)
  */
float CompMotor_GetSpeedIqFF(const Motor_t *m)
{
#if ENABLE_COGGING_COMP
    float iq_ff = 0.0f;

    /* 1. 库仑摩擦前馈：设置 0.5rpm 死区，防止位置保持时反复换向抖动 */
    float ref_rpm = (m->mode == CTRL_MODE_SPEED) ? m->target_vel : m->vel_ref;
    if (ref_rpm > 0.5f)
    {
        iq_ff += COMP_FRICTION_A;
    }
    if (ref_rpm < -0.5f)
    {
        iq_ff -= COMP_FRICTION_A;
    }

#if ENABLE_COGGING_LUT
    /* 2. 齿槽转矩查表前馈：带速度超前角补偿，抵消电流环与采样延迟 */
    float omega = m->speed_rpm * (FOC_TWO_PI / 60.0f);
    float lead = FOC_WrapAngle(m->mech_angle + omega * COMP_COGGING_LEAD_S);
    iq_ff += LookupCogging(lead);
#endif

    return iq_ff;
#else
    (void)m;
    return 0.0f;
#endif
}