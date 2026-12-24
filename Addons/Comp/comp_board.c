/**
  * @file comp_board.c
  * @brief 本板专属速度环调优（36 阶测速净化 / 低速增益调度 / 齿槽与摩擦前馈）
  * @note 标定数据仅对应 JF-探索者 V1.1 + TYI-4008 + VCE2755Q，更换硬件时请在 comp_config.h 关闭对应开关；
  *       通用 FOC 物理补偿放在 comp.c，本文件专门隔离与单套硬件强相关的实测补丁。
  */

/* Includes */
#include "comp_board.h"
#include "comp_config.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#if COMP_COGGING_FF_EN
#include "cogging_table.h"
#endif /* COMP_COGGING_FF_EN */

/* 私有状态与常量 */
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
static bool spd_inited = false; /*!< 净化测速历史已初始化标志（首拍只记录基准角不做差分） */
static float prev_spd_angle = 0.0f; /*!< 上一拍净化后的机械角，用于 1 kHz 差分测速 (rad) */
static float spd_lpf_rpm = 0.0f; /*!< 经 36 阶净化与调度低通滤波后的转速 (rpm) */
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */

#if COMP_COGGING_FF_EN
/* 齿槽查表长度均为 2 的幂，便于用位掩码 & (size - 1) 零分支处理首尾回绕 */
#define COGGING_LO_SIZE 256U /*!< 低频段齿槽表长（覆盖 1~24 阶空间谐波） */
#define COGGING_HI_SIZE 1024U /*!< 高频段齿槽表长（覆盖 25~128 阶齿槽主谐波） */

static float Cogging_Lookup(const float *lut, uint32_t size, float angle_rad);
#endif /* COMP_COGGING_FF_EN */

/* 对外函数 */

/**
  * @brief 复位板级速度调优历史状态
  * @note 停机或重启时清零 spd_inited，防止重新切入闭环首拍产生巨大差分尖峰
  */
void CompBoard_Reset(void)
{
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
    spd_inited = false;
    prev_spd_angle = 0.0f;
    spd_lpf_rpm = 0.0f;
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */
}

/**
  * @brief 1 kHz 速度环输入：低速增益调度与 VCE2755Q 36 阶测速净化
  * @param m 电机句柄
  * @note 启用后会用净化并低通滤波后的转速覆盖 motor.c 的基础差分 m->speed_rpm；
  *       待命态也会持续调用本函数同步历史，以便电机滑行中重新使能时无扰切入。
  */
void CompBoard_SpeedIn(Motor_t *m)
{
#if COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN
    /*
     * 1. 确定本拍用于调度与 36 阶建模的参考转速 ref_rpm：
     *    - 速度/位置模式：优先采用平滑指令 speed_ref，避免实测转速噪声引起增益抖动；
     *    - 力矩模式：无速度给定，优先用上一拍已净化的 spd_lpf_rpm（而非刚被 motor.c 写入的未净化差分转速）；
     *    - 非运行态：跟随基础测速，保持状态连续。
     */
    float ref_rpm = 0.0f;
    if (m->state == MOTOR_STATE_RUN)
    {
        if (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION)
        {
            ref_rpm = m->speed_ref;
        }
        else if (m->mode == CTRL_MODE_TORQUE && spd_inited)
        {
            ref_rpm = spd_lpf_rpm;
        }
        else
        {
            ref_rpm = m->speed_rpm;
        }
    }

    float abs_rpm = fabsf(ref_rpm);
    float tau_lpf_s = SPEED_LPF_TAU_S;

    /*
     * 2. 低速高刚度 -> 中高速平滑退回调度：
     *    - 速度模式低速段需要较高 Kp/Ki 压低齿槽与摩擦波动，并缩短 tau_lpf_s 保持相位裕度；
     *    - 位置模式静止/微步段单独采用更高相位裕度组合（较低 Kp + 更短 tau），消除 70 Hz 内环谐振微振；
     *    - 中高速段通过 ratio 平滑退回保守增益与较长滤波常数，抑制高频编码器噪声放大。
     */
#if COMP_SPEED_SCHED_EN
    bool is_pos = (m->state == MOTOR_STATE_RUN && m->mode == CTRL_MODE_POSITION);
    float low_kp = is_pos ? COMP_POS_LOW_KP : COMP_SPEED_LOW_KP;
    float low_ki = is_pos ? COMP_POS_LOW_KI : COMP_SPEED_LOW_KI;
    float low_tau = is_pos ? COMP_POS_LOW_TAU_S : COMP_SPEED_LOW_TAU_S;
    float ratio = Comp_FadeWeight(abs_rpm, COMP_SPEED_SCHED_LO_RPM, COMP_SPEED_SCHED_HI_RPM);
    tau_lpf_s = low_tau + ratio * (SPEED_LPF_TAU_S - low_tau);

    if (m->state == MOTOR_STATE_RUN &&
        (m->mode == CTRL_MODE_SPEED || m->mode == CTRL_MODE_POSITION))
    {
        m->pid_speed.kp = low_kp + ratio * (SPEED_LOOP_KP - low_kp);
        m->pid_speed.ki = low_ki + ratio * (SPEED_LOOP_KI - low_ki);
    }
#endif /* COMP_SPEED_SCHED_EN */

    /*
     * 3. 扣除 VCE2755Q 编码器 36 阶随速空间角误差：
     *    - 该误差幅值随转速近似线性增大（amp0 + k * |rpm|），经差分测速会被放大为明显的 36 阶伪速度纹波；
     *    - 低速时幅值微弱，经 gain_h36 平滑淡入；超前量 wm * lead 用于对齐编码器内部采样延时；
     *    - 净化后的 spd_angle 仅用于 1 kHz 测速，绝不修改换相电角度和累计机械位置 total_pos。
     */
    float spd_angle = m->mech_angle;
#if COMP_SPEED_H36_EN
    float gain_h36 = Comp_FadeWeight(abs_rpm, COMP_H36_FADE_LO_RPM, COMP_H36_FADE_HI_RPM);
    if (gain_h36 > 0.0f)
    {
        float amp_rad = COMP_H36_AMP0_RAD + COMP_H36_AMP_K_RAD_RPM * abs_rpm;
        float wm = ref_rpm * (FOC_TWO_PI / 60.0f);
        float arg = 36.0f * (m->mech_angle + wm * COMP_H36_LEAD_S) + COMP_H36_PHASE_RAD;
        float s36 = 0.0f;
        float c36 = 0.0f;

        FOC_SinCos(arg, &s36, &c36);
        spd_angle = FOC_WrapAngle(m->mech_angle - gain_h36 * amp_rad * c36);
    }
#endif /* COMP_SPEED_H36_EN */

    /* 4. 差分测速 + 一阶低通滤波，并用纯净结果覆盖 motor.c 的基础差分 m->speed_rpm */
    if (!spd_inited)
    {
        /* 首拍只锁存基准角与初始转速，不做差分 */
        prev_spd_angle = spd_angle;
        spd_lpf_rpm = m->speed_rpm;
        spd_inited = true;
    }
    else
    {
        /* 最短弧长增量 d_angle ∈ [-π, π)，避免 0/2π 过零跳变 */
        float d_angle = FOC_WrapPi(spd_angle - prev_spd_angle);
        float raw_rpm = (d_angle / SLOW_LOOP_DT) * (60.0f / FOC_TWO_PI);
        float alpha = SLOW_LOOP_DT / (tau_lpf_s + SLOW_LOOP_DT);

        prev_spd_angle = spd_angle;
        spd_lpf_rpm += alpha * (raw_rpm - spd_lpf_rpm);
        m->speed_rpm = spd_lpf_rpm;
    }
#else
    (void)m;
#endif /* COMP_SPEED_SCHED_EN || COMP_SPEED_H36_EN */
}

/**
  * @brief 1 kHz 速度环输出前馈：库仑摩擦 + 双频段齿槽转矩 LUT
  * @param m 电机句柄（在速度 PI 输出的基础上叠加前馈 q 轴电流 m->iq_ref）
  */
void CompBoard_SpeedFF(Motor_t *m)
{
#if COMP_COGGING_FF_EN
    /* 仅在速度/位置闭环叠加转矩前馈，力矩与开环模式保持原始给定 */
    if (m->mode != CTRL_MODE_SPEED && m->mode != CTRL_MODE_POSITION)
    {
        return;
    }

    /* 1. 库仑摩擦前馈：仅速度模式按参考转速方向提供恒定偏置电流，位置模式交由速度环积分单调吸收防极限环 */
    float abs_rpm = fabsf(m->speed_ref);
    float iq_fric = 0.0f;
    if (m->mode == CTRL_MODE_SPEED && abs_rpm >= COMP_COGGING_DEADBAND_RPM)
    {
        iq_fric = (m->speed_ref > 0.0f) ? COMP_COGGING_FRIC_A : -COMP_COGGING_FRIC_A;
    }

    /*
     * 2. 双频段齿槽转矩查表前馈：
     *    - 查表角提前 wm * lead_s，抵消 1 kHz 慢环 + 电流环的响应延时，让前馈力矩准确打在齿槽波峰上；
     *    - 高速时 1 kHz 慢环已无法准确跟踪高阶齿槽频率，相位滞后会变“抵消”为“放大”，
     *      因此高频表（25~128 阶）在较低转速率先淡出，低频表（1~24 阶）在更高转速再淡出。
     */
    float wm = m->speed_ref * (FOC_TWO_PI / 60.0f);
    float lut_angle = FOC_WrapAngle(m->mech_angle + wm * COMP_COGGING_LEAD_S);
    float gain_lo = 1.0f - Comp_FadeWeight(abs_rpm, COMP_COGGING_LO_FADE_LO_RPM, COMP_COGGING_LO_FADE_HI_RPM);
    float gain_hi = 1.0f - Comp_FadeWeight(abs_rpm, COMP_COGGING_HI_FADE_LO_RPM, COMP_COGGING_HI_FADE_HI_RPM);
    float iq_cog = 0.0f;

    if (gain_lo > 0.0f)
    {
        iq_cog += gain_lo * Cogging_Lookup(cogging_lo_256, COGGING_LO_SIZE, lut_angle);
    }
    if (gain_hi > 0.0f)
    {
        iq_cog += gain_hi * Cogging_Lookup(cogging_hi_1024, COGGING_HI_SIZE, lut_angle);
    }

    /* 3. 先对总前馈量独立限幅（防标定异常冲垮力矩环），再叠加到 iq_ref 并做总电流限幅 */
    float iq_ff = FOC_Clamp(iq_fric + iq_cog, -COMP_COGGING_FF_MAX_A, COMP_COGGING_FF_MAX_A);
    m->iq_ref = FOC_Clamp(m->iq_ref + iq_ff, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);
#else
    (void)m;
#endif /* COMP_COGGING_FF_EN */
}

/* 私有函数实现 */

#if COMP_COGGING_FF_EN
/*
 * 半箱对齐周期线性插值查表：
 * - 离线标定表将 [0, 2π) 均分为 size 个桶，第 k 项存的是桶中心 (k + 0.5) 处的平均值，故先减 0.5f 对齐桶心；
 * - floorf() 可正确处理 pos ∈ [-0.5, 0) 的首尾跨界区间（i0 = -1）；
 * - 依赖 size 为 2 的幂，位掩码 & (size - 1) 自动将 -1 回绕到 size - 1、将 size 回绕到 0。
 */
static float Cogging_Lookup(const float *lut, uint32_t size, float angle_rad)
{
    float pos = angle_rad * ((float)size / FOC_TWO_PI) - 0.5f;
    int32_t i0 = (int32_t)floorf(pos);
    float frac = pos - (float)i0;
    uint32_t mask = size - 1U;
    uint32_t idx0 = ((uint32_t)i0) & mask;
    uint32_t idx1 = (idx0 + 1U) & mask;

    return lut[idx0] + frac * (lut[idx1] - lut[idx0]);
}
#endif /* COMP_COGGING_FF_EN */
