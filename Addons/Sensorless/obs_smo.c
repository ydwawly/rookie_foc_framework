/**
  ******************************************************************************
  * @file    obs_smo.c
  * @brief   滑模观测器实现 (Active-Flux ZOH + 连续饱和 + 自适应 LPF + 相位补偿 PLL)。
  *          严格实现统一 4 函数契约，未启用时自动裁剪为零开销。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "obs_smo.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include <string.h>

#if (OBS_ACTIVE_TYPE == OBS_TYPE_SMO) || (OBS_SHADOW_TYPE == OBS_TYPE_SMO)

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  快速反正切逼近：全实数域最大误差 < 0.28°，免 20kHz 中断调 atanf。
  * @param  x 输入比值 (ωe / ωc_lpf)
  * @retval 近似 atan(x) (rad)
  */
static inline float FastAtan(float x)
{
    float ax = fabsf(x);
    if (ax <= 1.0f)
    {
        return x / (1.0f + 0.28f * x * x);
    }

    float sign = (x >= 0.0f) ? FOC_HALF_PI : -FOC_HALF_PI;
    return sign - x / (x * x + 0.28f);
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  同步电机参数并预计算 ZOH 离散系数与 PLL 增益。
  * @param  smo 滑模观测器实例指针
  * @param  params 统一电机参数（只读）
  * @retval None
  * @note   含 expf()，在开中断上下文调用
  */
void ObsSmo_SyncParams(SmoObs_t *smo, const ObsMotorParams_t *params)
{
    float f_zoh = expf(-params->rs * params->dt / params->lq);
    float omega_n = FOC_TWO_PI * OBS_SMO_PLL_BW_HZ;

    smo->f_zoh = f_zoh;
    smo->g_zoh = (1.0f - f_zoh) / params->rs;
    smo->k_slide = OBS_SMO_K_SLIDE_V;
    smo->inv_band = 1.0f / OBS_SMO_I_BAND_A;
    smo->pll_kp = 1.41421356f * omega_n;
    smo->pll_ki = omega_n * omega_n;
    smo->we_to_rpm = 60.0f / (FOC_TWO_PI * (float)params->pole_pairs);
}

/**
  * @brief  盲启动复位：电流/反电势/判向/PLL 状态全部清零。
  * @param  smo 滑模观测器实例指针
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsSmo_Reset(SmoObs_t *smo, ObsOut_t *out)
{
    smo->i_hat_a = smo->i_hat_b = 0.0f;
    smo->e_hat_a = smo->e_hat_b = 0.0f;
    smo->e_prev_a = smo->e_prev_b = 0.0f;
    smo->dir_lpf = 0.0f;
    smo->dir_sign = 1.0f;
    smo->theta_raw = 0.0f;
    smo->omega_e_int = 0.0f;

    memset(out, 0, sizeof(*out));
}

/**
  * @brief  预设到已知转子电角度：估计电流置为实测值加速收敛。
  * @param  smo 滑模观测器实例指针
  * @param  init_theta 已知转子电角度 (rad)
  * @param  i_a 当前 α 轴电流 (A)
  * @param  i_b 当前 β 轴电流 (A)
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsSmo_Preset(SmoObs_t *smo, float init_theta, float i_a, float i_b, ObsOut_t *out)
{
    float theta = FOC_WrapAngle(init_theta);

    ObsSmo_Reset(smo, out);
    smo->i_hat_a = i_a;
    smo->i_hat_b = i_b;
    smo->theta_raw = theta;
    out->theta = theta;
}

/**
  * @brief  单步更新：ZOH 电流观测 + 自适应 LPF + 判向 + 相位补偿锁相。
  * @param  smo 滑模观测器实例指针
  * @param  u_a 对齐后的 α 轴有效电压 (V)
  * @param  u_b 对齐后的 β 轴有效电压 (V)
  * @param  i_a α 轴采样电流 (A)
  * @param  i_b β 轴采样电流 (A)
  * @param  dt 步进周期 (s)
  * @param  out 统一输出结构指针
  * @retval None
  */
void ObsSmo_Step(SmoObs_t *smo, float u_a, float u_b, float i_a, float i_b, float dt, ObsOut_t *out)
{
    /* 1. 连续饱和滑模面 + 精确 ZOH 电流观测 */
    float z_alpha = smo->k_slide * FOC_Clamp((smo->i_hat_a - i_a) * smo->inv_band, -1.0f, 1.0f);
    float z_beta = smo->k_slide * FOC_Clamp((smo->i_hat_b - i_b) * smo->inv_band, -1.0f, 1.0f);

    smo->i_hat_a = smo->f_zoh * smo->i_hat_a + smo->g_zoh * (u_a - z_alpha);
    smo->i_hat_b = smo->f_zoh * smo->i_hat_b + smo->g_zoh * (u_b - z_beta);

    /* 2. 速度自适应反电势低通 */
    float omega_lpf = FOC_Clamp(OBS_SMO_LPF_RATIO * fabsf(smo->omega_e_int),
                             FOC_TWO_PI * OBS_SMO_LPF_MIN_HZ,
                             FOC_TWO_PI * OBS_SMO_LPF_MAX_HZ);
    float alpha = (omega_lpf * dt) / (1.0f + omega_lpf * dt);

    smo->e_hat_a += alpha * (z_alpha - smo->e_hat_a);
    smo->e_hat_b += alpha * (z_beta - smo->e_hat_b);

    /* 3. 反电势叉积自动判向 */
    float cross_dir = smo->e_prev_a * smo->e_hat_b - smo->e_prev_b * smo->e_hat_a;
    smo->e_prev_a = smo->e_hat_a;
    smo->e_prev_b = smo->e_hat_b;
    smo->dir_lpf += 0.005f * (cross_dir - smo->dir_lpf);

    if (smo->dir_lpf > OBS_SMO_DIR_HYST)
    {
        smo->dir_sign = 1.0f;
    }
    else if (smo->dir_lpf < -OBS_SMO_DIR_HYST)
    {
        smo->dir_sign = -1.0f;
    }

    /* 4. 归一化叉积锁相 + 平滑角速度相位补偿 */
    float norm = sqrtf(smo->e_hat_a * smo->e_hat_a + smo->e_hat_b * smo->e_hat_b);

    float pll_err = 0.0f;
    bool locked = false;
    if (norm > OBS_SMO_E_MIN_V)
    {
        float sin_est, cos_est;
        FOC_SinCos(smo->theta_raw, &sin_est, &cos_est);
        pll_err = smo->dir_sign * (-smo->e_hat_a * cos_est - smo->e_hat_b * sin_est) / norm;
        locked = true;
    }

    smo->omega_e_int = FOC_Clamp(smo->omega_e_int + smo->pll_ki * pll_err * dt, -OBS_OMEGA_E_LIMIT, OBS_OMEGA_E_LIMIT);
    float omega_e = smo->omega_e_int + smo->pll_kp * pll_err;
    smo->theta_raw = FOC_WrapAngle(smo->theta_raw + omega_e * dt);

    /* 5. 填充统一输出与健康判据 */
    out->theta = FOC_WrapAngle(smo->theta_raw + FastAtan(smo->omega_e_int / omega_lpf));
    out->omega_e_int = smo->omega_e_int;
    out->omega_e = omega_e;
    out->speed_rpm = smo->omega_e_int * smo->we_to_rpm;
    out->signal_mag = norm;
    out->handoff_ok = (norm > (1.5f * OBS_SMO_E_MIN_V));
    out->signal_ok = locked;
}

#else

/* 算法未启用：占位类型定义避免空翻译单元 */
typedef int obs_smo_unused_t;

#endif /* OBS_ACTIVE_TYPE == OBS_TYPE_SMO || OBS_SHADOW_TYPE == OBS_TYPE_SMO */
