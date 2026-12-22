/**
  * @file comp.h
  * @brief FOC 进阶补偿插件接口与数据结构（5 个端口接入 motor.c）
  */

#ifndef COMP_H
#define COMP_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "motor.h"
#include "comp_config.h"
#include "motor_config.h"
#include "bsp_config.h"
#include "foc_math.h"
#include <stdbool.h>
#include <stdint.h>

/* 内部换算常量 */
#define COMP_DT_NS_TO_DUTY (1.0e-9f * BSP_PWM_FREQ_HZ) /*!< 死区时间 (ns) -> 占空比系数 */

#if COMP_DT_USE_3SEG
#define COMP_DT_D1 (COMP_DT_T1_NS * COMP_DT_NS_TO_DUTY)
#define COMP_DT_D2 (COMP_DT_T2_NS * COMP_DT_NS_TO_DUTY)
#define COMP_DT_D3 (COMP_DT_T3_NS * COMP_DT_NS_TO_DUTY)
#define COMP_DT_SLOPE1 (COMP_DT_D1 / COMP_DT_I1_A)
#define COMP_DT_SLOPE2 ((COMP_DT_D2 - COMP_DT_D1) / (COMP_DT_I2_A - COMP_DT_I1_A))
#define COMP_DT_BIAS2 (COMP_DT_D1 - COMP_DT_SLOPE2 * COMP_DT_I1_A)
#define COMP_DT_SLOPE3 ((COMP_DT_D3 - COMP_DT_D2) / (COMP_DT_I3_A - COMP_DT_I2_A))
#define COMP_DT_BIAS3 (COMP_DT_D2 - COMP_DT_SLOPE3 * COMP_DT_I2_A)
#else
#define COMP_DT_SIMPLE_D (COMP_DT_SIMPLE_NS * COMP_DT_NS_TO_DUTY)
#define COMP_DT_SIMPLE_SLOPE (COMP_DT_SIMPLE_D / COMP_DT_SIMPLE_KNEE_A)
#endif /* COMP_DT_USE_3SEG */

#define COMP_DT_OL_LPF_K ((FOC_TWO_PI * COMP_DT_OL_LPF_HZ * BSP_FAST_LOOP_DT) / \
                          (1.0f + FOC_TWO_PI * COMP_DT_OL_LPF_HZ * BSP_FAST_LOOP_DT)) /*!< 开环死区重构低通系数 */
#define COMP_COGGING_LO_SIZE 256U /*!< 低频齿槽表长（2 的幂） */
#define COMP_COGGING_HI_SIZE 1024U /*!< 高频齿槽表长（2 的幂） */

/* 单轴 SOGI 准谐振状态 */
typedef struct
{
    float v1; /*!< 同相谐振分量 (V) */
    float v2; /*!< 正交滞后 90° 分量 (V) */
} CompPirAxis_t;

/* 1 kHz 预计算 -> 20 kHz 复用的缓变系数 */
typedef struct
{
    float we_ld; /*!< ωe·Ld (Ω) */
    float we_lq; /*!< ωe·Lq (Ω) */
    float we_psi; /*!< ωe·ψf 反电势前馈 (V) */
    float sin_lead; /*!< 延时超前角 sin(ωe·τ) */
    float cos_lead; /*!< 延时超前角 cos(ωe·τ) */
#if COMP_PIR_6TH_EN
    float pir_w6_dt; /*!< 预畸变后的 6 次电角步长 2·sin(6·|ωe|·Ts/2) (rad) */
    float pir_sin_phi; /*!< 6 次谐波相位超前 sin(φ6) */
    float pir_cos_phi; /*!< 6 次谐波相位超前 cos(φ6) */
    float pir_kr_eff; /*!< 叠加转速窗权重后的有效增益 Kr·w (V/A) */
#endif /* COMP_PIR_6TH_EN */
} CompCache_t;

/* 滤波与历史状态 */
typedef struct
{
    float ol_id_lpf; /*!< 开环死区重构 d 轴低通电流 (A) */
    float ol_iq_lpf; /*!< 开环死区重构 q 轴低通电流 (A) */
    bool spd_inited; /*!< 净化测速历史已初始化 */
    float prev_spd_ang; /*!< 上拍净化测速机械角 (rad) */
    float spd_lpf; /*!< 滤波后的转速 (rpm) */
    bool vel_inited; /*!< 加速度前馈历史已初始化 */
    float prev_vel_ref; /*!< 上拍速度参考 (rpm) */
#if COMP_PIR_6TH_EN
    CompPirAxis_t pir_d; /*!< d 轴 6 次准谐振器状态 */
    CompPirAxis_t pir_q; /*!< q 轴 6 次准谐振器状态 */
#endif /* COMP_PIR_6TH_EN */
} CompHist_t;

/* 对外接口（仅 5 个插槽） */
void Comp_Reset(void);
void Comp_Voltage(Motor_t *m);
void Comp_Duty(Motor_t *m, float sin_t, float cos_t);
void Comp_SpeedIn(Motor_t *m);
void Comp_SpeedOut(Motor_t *m);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_H */
