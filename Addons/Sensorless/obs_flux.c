/**
  ******************************************************************************
  * @file    obs_flux.c
  * @brief   非线性有效磁链观测器实现 (Ortega + Boldea Active-Flux + 50Hz 临界阻尼 PLL)。
  *          严格实现统一 4 函数契约，未启用时自动裁剪为零开销。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "obs_flux.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include <string.h>

#if (OBS_ACTIVE_TYPE == OBS_TYPE_FLUX) || (OBS_SHADOW_TYPE == OBS_TYPE_FLUX)

/* Private define ------------------------------------------------------------*/
#define OBS_FLUX_DC_LPF_WC (FOC_TWO_PI * 3.0f) /*!< 直流磁链分量低通截止角频率 (rad/s) */
#define OBS_FLUX_DC_MIN_WE 30.0f /*!< 启用直流偏置估计的最低电角速度 (rad/s) */
#define OBS_FLUX_DC_MAX_V 0.08f /*!< 静止系电压偏置补偿钳位幅值 (V) */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  同步电机参数并预计算 PLL 增益与单位换算系数。
  * @param  flux 磁链观测器实例指针
  * @param  params 统一电机参数（只读）
  * @retval None
  */
void ObsFlux_SyncParams(FluxObs_t *flux, const ObsMotorParams_t *params)
{
    float omega_n = FOC_TWO_PI * OBS_FLUX_PLL_BW_HZ;

    flux->rs = params->rs;
    flux->lq = params->lq;
    flux->psi_f = params->psi_f;
    flux->psi_f_sq = params->psi_f * params->psi_f;
    flux->inv_psi_f_sq = 1.0f / flux->psi_f_sq;
    flux->pll_kp = 2.0f * omega_n; /* 阻尼比 ζ = 1.0 临界阻尼，无 PLL 谐振起峰 */
    flux->pll_ki = omega_n * omega_n;
    flux->we_to_rpm = 60.0f / (FOC_TWO_PI * (float)params->pole_pairs);
}

/**
  * @brief  盲启动复位：磁链初值置 ψf∠0°，输出清零。
  * @param  flux 磁链观测器实例指针
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsFlux_Reset(FluxObs_t *flux, ObsOut_t *out)
{
    flux->flux_alpha = flux->psi_f;
    flux->flux_beta = 0.0f;
    flux->theta = 0.0f;
    flux->omega_e_int = 0.0f;
    flux->psi_dc_a = flux->psi_dc_b = 0.0f;
    flux->u_dc_a = flux->u_dc_b = 0.0f;

    memset(out, 0, sizeof(*out));
    out->signal_mag = flux->psi_f;
}

/**
  * @brief  将有效磁链预设到已知转子电角度（ALIGN 结束瞬间调用）。
  * @param  flux 磁链观测器实例指针
  * @param  init_theta 已知转子电角度 (rad)
  * @param  i_a 当前 α 轴电流 (A)
  * @param  i_b 当前 β 轴电流 (A)
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsFlux_Preset(FluxObs_t *flux, float init_theta, float i_a, float i_b, ObsOut_t *out)
{
    float theta = FOC_WrapAngle(init_theta);
    float sin_t, cos_t;
    FOC_SinCos(theta, &sin_t, &cos_t);

    flux->flux_alpha = flux->psi_f * cos_t + flux->lq * i_a;
    flux->flux_beta = flux->psi_f * sin_t + flux->lq * i_b;
    flux->theta = theta;
    flux->omega_e_int = 0.0f;
    flux->psi_dc_a = flux->psi_dc_b = 0.0f;
    flux->u_dc_a = flux->u_dc_b = 0.0f;

    memset(out, 0, sizeof(*out));
    out->theta = theta;
    out->signal_mag = flux->psi_f;
    out->handoff_ok = true;
    out->signal_ok = true;
}

/**
  * @brief  单步更新：Ortega 非线性修正 + 归一化叉积锁相 + 健康判据输出。
  * @param  flux 磁链观测器实例指针
  * @param  u_a 对齐后的 α 轴有效电压 (V)
  * @param  u_b 对齐后的 β 轴有效电压 (V)
  * @param  i_a α 轴采样电流 (A)
  * @param  i_b β 轴采样电流 (A)
  * @param  dt 步进周期 (s)
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsFlux_Step(FluxObs_t *flux, float u_a, float u_b, float i_a, float i_b, float dt, ObsOut_t *out)
{
    /* 1. 速度自适应径向收敛增益：低速防死区掰偏，高速抑直流漂移 */
    float k_obs = FOC_Clamp(OBS_FLUX_K_RATIO * fabsf(flux->omega_e_int), OBS_FLUX_K_MIN, OBS_FLUX_K_MAX);
    float gain = 0.5f * k_obs * flux->inv_psi_f_sq;

    /* 2. 扣除 Lq*i 得到零凸极相角误差的有效磁链 ψa，执行 Ortega 非线性修正 */
    float psi_a = flux->flux_alpha - flux->lq * i_a;
    float psi_b = flux->flux_beta - flux->lq * i_b;
    float eta = flux->psi_f_sq - (psi_a * psi_a + psi_b * psi_b);
    float eta_lim = 4.0f * flux->psi_f_sq;
    eta = FOC_Clamp(eta, -eta_lim, eta_lim);

    flux->flux_alpha += dt * (u_a - flux->rs * i_a - flux->u_dc_a + gain * psi_a * eta);
    flux->flux_beta += dt * (u_b - flux->rs * i_b - flux->u_dc_b + gain * psi_b * eta);

    /* 3. 提取更新后有效磁链并做归一化叉积锁相 */
    psi_a = flux->flux_alpha - flux->lq * i_a;
    psi_b = flux->flux_beta - flux->lq * i_b;
    float norm = sqrtf(psi_a * psi_a + psi_b * psi_b);

    float pll_err = 0.0f;
    bool locked = false;
    if (norm > (0.25f * flux->psi_f))
    {
        float sin_est, cos_est;
        FOC_SinCos(flux->theta, &sin_est, &cos_est);
        pll_err = (psi_b * cos_est - psi_a * sin_est) / norm;
        locked = true;
    }

    flux->omega_e_int = FOC_Clamp(flux->omega_e_int + flux->pll_ki * pll_err * dt, -OBS_OMEGA_E_LIMIT, OBS_OMEGA_E_LIMIT);
    float omega_e = flux->omega_e_int + flux->pll_kp * pll_err;
    flux->theta = FOC_WrapAngle(flux->theta + omega_e * dt);

    /* 3.5 直流偏置自适应估计：锁相且转速足够时，低通提取磁链直流分量并积分成电压偏置扣除 */
    if (locked && fabsf(flux->omega_e_int) > OBS_FLUX_DC_MIN_WE)
    {
        const float wdt = OBS_FLUX_DC_LPF_WC * dt;
        const float alpha = wdt / (1.0f + wdt);
        flux->psi_dc_a += alpha * (psi_a - flux->psi_dc_a);
        flux->psi_dc_b += alpha * (psi_b - flux->psi_dc_b);

        const float k_dc_dt = 3.0f * k_obs * dt;
        flux->u_dc_a = FOC_Clamp(flux->u_dc_a + k_dc_dt * flux->psi_dc_a,
                                 -OBS_FLUX_DC_MAX_V, OBS_FLUX_DC_MAX_V);
        flux->u_dc_b = FOC_Clamp(flux->u_dc_b + k_dc_dt * flux->psi_dc_b,
                                 -OBS_FLUX_DC_MAX_V, OBS_FLUX_DC_MAX_V);
    }

    /* 4. 填充统一输出与健康判据 */
    out->theta = flux->theta;
    out->omega_e_int = flux->omega_e_int;
    out->omega_e = omega_e;
    out->speed_rpm = flux->omega_e_int * flux->we_to_rpm;
    out->signal_mag = norm;
    out->handoff_ok = locked && (norm >= (0.65f * flux->psi_f)) && (norm <= (1.50f * flux->psi_f));
    out->signal_ok = (norm >= (0.40f * flux->psi_f));
}

#else

/* 算法未启用：占位类型定义避免空翻译单元 */
typedef int obs_flux_unused_t;

#endif /* OBS_ACTIVE_TYPE == OBS_TYPE_FLUX || OBS_SHADOW_TYPE == OBS_TYPE_FLUX */
