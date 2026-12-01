/**
  ******************************************************************************
  * @file    foc_math.c
  * @brief   FOC 数学库核心变换实现。
  *          面向 20kHz 中断的高性能实现：
  *           + 角度规约：整圈相减法，跨多圈仍为常数耗时
  *           + 快速正余弦：象限折叠 + 四阶泰勒展开
  *           + Clarke/Park/反Park：等幅值变换
  *           + SVPWM：七段式中点平移（零序注入），免扇区判断
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "foc_math.h"
#include <math.h>
#include <stdint.h>

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  将任意角度规约到 [0, 2π) 区间。
  */
float FOC_WrapAngle(float rad)
{
    int32_t turns = (int32_t)(rad * FOC_INV_TWO_PI);
    float angle = rad - (float)turns * FOC_TWO_PI;

    if (angle < 0.0f)
    {
        angle += FOC_TWO_PI;
    }
    if (angle >= FOC_TWO_PI)
    {
        angle -= FOC_TWO_PI;
    }

    return angle;
}

/**
  * @brief  快速正余弦计算（象限折叠 + 四阶泰勒展开）。
  */
void FOC_SinCos(float theta, float *sin_t, float *cos_t)
{
    int32_t q = (int32_t)(theta * FOC_TWO_OVER_PI + 0.5f);
    float x = theta - (float)q * FOC_HALF_PI;
    float x2 = x * x;

    float s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f - 0.00019841f * x2)));
    float c = 1.0f + x2 * (-0.5f + x2 * (0.04166667f - 0.00138889f * x2));

    switch ((uint32_t)q & 3U)
    {
        case 0U:
            *sin_t = s;
            *cos_t = c;
            break;
        case 1U:
            *sin_t = c;
            *cos_t = -s;
            break;
        case 2U:
            *sin_t = -s;
            *cos_t = -c;
            break;
        default:
            *sin_t = -c;
            *cos_t = s;
            break;
    }
}

/**
  * @brief  Clarke 变换：三相静止 ABC → 两相静止 αβ（等幅值变换）。
  */
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta)
{
    *i_alpha = ia;
    *i_beta = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

/**
  * @brief  Park 变换：两相静止 αβ → 两相旋转 dq。
  */
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q)
{
    *d = alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

/**
  * @brief  反 Park 变换：两相旋转 dq → 两相静止 αβ。
  */
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta)
{
    *alpha = d * cos_t - q * sin_t;
    *beta = d * sin_t + q * cos_t;
}

/**
  * @brief  初始化 SVPWM 调制预计算参数。
  */
FOC_Modulation_t FOC_ModulationInit(float vbus, float duty_margin)
{
    FOC_Modulation_t mod = { 0 };

    if (!isfinite(vbus) || vbus < 1.0f)
    {
        return mod;
    }

    mod.inv_vbus = 1.0f / vbus;
    mod.u_max = FOC_MaxPhaseVolt(vbus, duty_margin);
    mod.u_max_sq = mod.u_max * mod.u_max;

    return mod;
}

/**
  * @brief  七段式 SVPWM（中点平移零序注入，免扇区判断）。
  * @retval 圆形限幅缩放系数：未饱和返回 1.0f，饱和返回 (0, 1)，非法输入返回 0.0f
  */
float FOC_SVPWM(float u_alpha, float u_beta, const FOC_Modulation_t *mod, float *da, float *db, float *dc)
{
    if (!(mod->inv_vbus > 0.0f))
    {
        *da = *db = *dc = 0.5f;
        return 0.0f;
    }

    float u_sq = u_alpha * u_alpha + u_beta * u_beta;
    if (!isfinite(u_sq))
    {
        *da = *db = *dc = NAN;
        return 0.0f;
    }

    /* 1. 圆形电压限幅 */
    float sat_scale = 1.0f;
    if (u_sq > mod->u_max_sq)
    {
        sat_scale = mod->u_max / sqrtf(u_sq);
        u_alpha *= sat_scale;
        u_beta *= sat_scale;
    }

    /* 2. 反 Clarke 得到三相电压 */
    float ua = u_alpha;
    float ub = -0.5f * u_alpha + FOC_SQRT3_HALF * u_beta;
    float uc = -0.5f * u_alpha - FOC_SQRT3_HALF * u_beta;

    /* 3. 中点平移（等效七段式 SVPWM）并转为占空比 */
    float u_hi = (ua > ub) ? ua : ub;
    float u_lo = (ua < ub) ? ua : ub;
    if (uc > u_hi)
    {
        u_hi = uc;
    }
    if (uc < u_lo)
    {
        u_lo = uc;
    }

    float u_mid = 0.5f * (u_hi + u_lo);
    float inv_vbus = mod->inv_vbus;
    *da = 0.5f + (ua - u_mid) * inv_vbus;
    *db = 0.5f + (ub - u_mid) * inv_vbus;
    *dc = 0.5f + (uc - u_mid) * inv_vbus;

    return sat_scale;
}