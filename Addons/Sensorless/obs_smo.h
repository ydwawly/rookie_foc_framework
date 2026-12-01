/**
  ******************************************************************************
  * @file    obs_smo.h
  * @brief   滑模观测器 (Active-Flux ZOH SMO + 自适应 LPF + 相位补偿 PLL)。
  *          纯数学算法对象，零依赖 motor.h 与芯片外设头文件。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_OBS_SMO_H
#define ROOKIE_FOC_FRAMEWORK_OBS_SMO_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "obs_sensorless.h"

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 滑模观测器内部状态
  */
typedef struct
{
    /* 缓存参数 */
    float f_zoh; /*!< 离散状态转移系数 exp(-Rs·dt/Lq) */
    float g_zoh; /*!< 离散输入增益 (1 - F) / Rs (A/V) */
    float k_slide; /*!< 滑模饱和电压幅值 (V) */
    float inv_band; /*!< 1 / 线性边界层宽度 (1/A) */
    float pll_kp; /*!< 归一化叉积 PLL 比例增益 (rad/s) */
    float pll_ki; /*!< 归一化叉积 PLL 积分增益 (rad/s^2) */
    float we_to_rpm; /*!< 电角速度 (rad/s) → 机械转速 (rpm) */

    /* 运行状态 */
    float i_hat_a, i_hat_b; /*!< α/β 轴估计电流 (A) */
    float e_hat_a, e_hat_b; /*!< α/β 轴滤波后反电势 (V) */
    float e_prev_a, e_prev_b; /*!< 上一拍反电势（叉积判向用） */
    float dir_lpf; /*!< 方向叉积低通值 */
    float dir_sign; /*!< 自动判向符号 (+1.0f / -1.0f) */
    float theta_raw; /*!< 相位补偿前 PLL 电角度 [0, 2π) (rad) */
    float omega_e_int; /*!< PLL 积分电角速度 (rad/s) */
} SmoObs_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup OBS_SMO_Exported_Functions 滑模观测器统一 4 函数契约
  * @brief    函数详细说明见 obs_smo.c 定义处
  * @{
  */
void ObsSmo_SyncParams(SmoObs_t *smo, const ObsMotorParams_t *params);
void ObsSmo_Reset(SmoObs_t *smo, ObsOut_t *out);
void ObsSmo_Preset(SmoObs_t *smo, float init_theta, float i_a, float i_b, ObsOut_t *out);
void ObsSmo_Step(SmoObs_t *smo, float u_a, float u_b, float i_a, float i_b, float dt, ObsOut_t *out);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_OBS_SMO_H */
