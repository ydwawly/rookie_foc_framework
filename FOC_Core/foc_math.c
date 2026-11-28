//
// Created by Administrator on 2026/11/28.
//

#include "foc_math.h"
#include <math.h>
#include <stdint.h>

float FOC_WrapAngle(float rad)
{
    int32_t turns = (int32_t)(rad * FOC_INV_TWO_PI);
    float angle = rad - (float)turns * FOC_TWO_PI;
    if (angle < 0.0f) angle += FOC_TWO_PI;
    if (angle >= FOC_TWO_PI) angle -= FOC_TWO_PI;
    return angle;
}

void FOC_SinCos(float theta, float *sin_t, float *cos_t)
{
    // 将角度归约到 [-π/4, +π/4]，再做高阶泰勒展开
    int32_t q = (int32_t)(theta * FOC_TWO_OVER_PI + 0.5f);
    float x  = theta - (float)q * FOC_HALF_PI;
    float x2 = x * x;

    float s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f - 0.00019841f * x2)));
    float c = 1.0f + x2 * (-0.5f + x2 * (0.04166667f - 0.00138889f * x2));

    switch ((uint32_t)q & 3U)
    {
    case 0U: *sin_t =  s; *cos_t =  c; break;
    case 1U: *sin_t =  c; *cos_t = -s; break;
    case 2U: *sin_t = -s; *cos_t = -c; break;
    default: *sin_t = -c; *cos_t =  s; break;
    }
}

void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta)
{
    *i_alpha = ia;
    *i_beta  = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q)
{
    *d =  alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta)
{
    *alpha = d * cos_t - q * sin_t;
    *beta  = d * sin_t + q * cos_t;
}

void FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin,float *da, float *db, float *dc)
{
    if (vbus < 1.0f)
    {
        *da = *db = *dc = 0.5f;
        return;
    }
    // 1. 圆形电压限幅：保留占空比余量，确保线性调制不失真
    float u_max = 2.0f * duty_margin * FOC_INV_SQRT3 * 0.95f * vbus;
    float u_sq = u_alpha * u_alpha + u_beta * u_beta;
    if (u_sq > u_max * u_max)
    {
        float scale = u_max / sqrtf(u_sq);
        u_alpha *= scale;
        u_beta *= scale;
    }
    // 2. 反 Clarke 得到三相参考相电压
    float ua =  u_alpha;
    float ub = -0.5f * u_alpha + FOC_SQRT3_HALF * u_beta;
    float uc = -0.5f * u_alpha - FOC_SQRT3_HALF * u_beta;

    // 3. 中点平移（注入零序共模电压），使三相波形居中对称
    float u_hi  = fmaxf(ua, fmaxf(ub, uc));
    float u_lo  = fminf(ua, fminf(ub, uc));
    float u_mid = 0.5f * (u_hi + u_lo);

    float inv_vbus = 1.0f / vbus;
    *da = 0.5f + (ua - u_mid) * inv_vbus;
    *db = 0.5f + (ub - u_mid) * inv_vbus;
    *dc = 0.5f + (uc - u_mid) * inv_vbus;
}