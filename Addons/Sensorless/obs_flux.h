/**
  ******************************************************************************
  * @file    obs_flux.h
  * @brief   非线性有效磁链观测器 (Ortega Active-Flux + 临界阻尼叉积 PLL)。
  *          纯数学算法对象，零依赖 motor.h 与芯片外设头文件。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_OBS_FLUX_H
#define ROOKIE_FOC_FRAMEWORK_OBS_FLUX_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "obs_sensorless.h"

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 非线性有效磁链观测器内部状态
  */
typedef struct
{
    /* 缓存参数 */
    float rs; /*!< 相电阻 Rs (Ω) */
    float lq; /*!< q 轴电感 Lq (H)，用于构造零凸极误差的有效磁链 */
    float psi_f; /*!< 永磁磁链 ψf (Wb) */
    float psi_f_sq; /*!< ψf^2 缓存 */
    float inv_psi_f_sq; /*!< 1 / ψf^2 缓存 */
    float pll_kp; /*!< 临界阻尼归一化 PLL 比例增益 (2·ωn) */
    float pll_ki; /*!< 临界阻尼归一化 PLL 积分增益 (ωn^2) */
    float we_to_rpm; /*!< 电角速度 (rad/s) → 机械转速 (rpm) */

    /* 运行状态 */
    float flux_alpha, flux_beta; /*!< 定子总磁链估计 ψs (Wb) */
    float psi_dc_a, psi_dc_b; /*!< 有效磁链直流分量 (Wb) */
    float u_dc_a, u_dc_b; /*!< 静止系电压偏置 (V) */
    float theta; /*!< 估计电角度 [0, 2π) (rad) */
    float omega_e_int; /*!< PLL 积分电角速度 (rad/s) */
} FluxObs_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup OBS_FLUX_Exported_Functions 磁链观测器统一 4 函数契约
  * @brief    函数详细说明见 obs_flux.c 定义处
  * @{
  */
void ObsFlux_SyncParams(FluxObs_t *flux, const ObsMotorParams_t *params);
void ObsFlux_Reset(FluxObs_t *flux, ObsOut_t *out);
void ObsFlux_Preset(FluxObs_t *flux, float init_theta, float i_a, float i_b, ObsOut_t *out);
void ObsFlux_Step(FluxObs_t *flux, float u_a, float u_b, float i_a, float i_b, float dt, ObsOut_t *out);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_OBS_FLUX_H */
