//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H
#define ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H

#include "motor.h"
#include <stdbool.h>

// 20kHz 时钟下：20 ticks = 1 ms
#define CALIB_ALIGN_TICKS    10000U   // 0.5 s：0° 电角度软起对齐
#define CALIB_SWEEP_TICKS    30000U   // 1.5 s：匀速扫 1 个电周期 (2π)
#define CALIB_HOLD_TICKS      6000U   // 0.3 s：到达终点后等待静止
#define CALIB_SAMPLE_TICKS    2000U   // 0.1 s：末段采样求平均

typedef enum {
    CALIB_IDLE = 0,
    CALIB_RUNNING,
    CALIB_OK,
    CALIB_FAILED
} CalibStatus_t;

typedef enum {
    STEP_ALIGN = 0,     // 1. 0° 预对齐
    STEP_SWEEP_FWD,     // 2. 正向扫 0 -> +2π（判方向 + 验极对数）
    STEP_HOLD_FWD,      // 3. +2π 稳态采样（带正向摩擦偏置）
    STEP_SWEEP_BWD,     // 4. 反向扫 +2π -> 0
    STEP_HOLD_BWD       // 5. 0° 稳态采样（带反向摩擦偏置）-> 算平均零位
} CalibStep_t;

/** @brief 重置校准内部状态，准备启动一次新的零位与方向校准。 */
void CalibZero_Start(void);

/**
 * @brief 20kHz 校准步进函数（仅输出 αβ 电压，不直接操作 PWM 硬件）。
 * @param m          电机核心实例（成功后自动写回 encoder_sign 和 elec_zero）
 * @param raw_angle  编码器原始单圈角度 [0, 2π) (rad)
 * @param u_alpha    输出目标 α 轴电压 (V)
 * @param u_beta     输出目标 β 轴电压 (V)
 * @return true 校准仍在进行；false 校准已结束（成功或失败，由上层关断 PWM）
 */
bool CalibZero_FastTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta);

/** @brief 查询最近一次校准结果与实测估算极对数（供调试器核对）。 */
CalibStatus_t CalibZero_GetStatus(void);
float         CalibZero_GetEstPolePairs(void);
#endif //ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H