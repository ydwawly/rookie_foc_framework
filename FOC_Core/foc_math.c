/**
  * @file foc_math.c
  * @brief FOC 核心数学库实现（平台无关，硬件加速通过 foc_port.h 注入）
  */

/* Includes ------------------------------------------------------------------*/
#include "foc_math.h"
#include "foc_port.h"
#include <math.h>
#include <stdint.h>

/* 对外函数 ------------------------------------------------------------------*/

/**
  * @brief 初始化数学库硬件加速外设（若平台提供 CORDIC 等）
  */
void FOC_Math_Init(void)
{
    FOC_Port_MathInit();
}

/**
  * @brief 将任意角度归一化到 [0, 2π)
  * @param rad 输入角度 (rad)
  * @retval 归一化后的角度 [0, 2π) (rad)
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
  * @brief 计算正余弦（已落在 [0, 2π) 时跳过规约，优先走硬件 CORDIC）
  * @param theta 输入角度 (rad)
  * @param sin_t 正弦输出指针
  * @param cos_t 余弦输出指针
  */
void FOC_SinCos(float theta, float *sin_t, float *cos_t)
{
    if (theta < 0.0f || theta >= FOC_TWO_PI)
    {
        theta = FOC_WrapAngle(theta);
    }

#if FOC_PORT_HAS_HW_SINCOS
    FOC_Port_SinCosWrapped(theta, sin_t, cos_t);
#else
    /* 无硬件 CORDIC 时使用象限折叠 + 泰勒多项式近似 */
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
#endif /* FOC_PORT_HAS_HW_SINCOS */
}

/**
  * @brief 等幅值 Clarke 变换（ABC -> αβ，依赖 ia + ib + ic = 0）
  * @param ia A 相电流 (A)
  * @param ib B 相电流 (A)
  * @param i_alpha α 轴电流输出指针 (A)
  * @param i_beta β 轴电流输出指针 (A)
  */
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta)
{
    *i_alpha = ia;
    *i_beta = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

/**
  * @brief Park 变换（αβ -> dq）
  * @param alpha α 轴分量
  * @param beta β 轴分量
  * @param sin_t 电角度正弦值
  * @param cos_t 电角度余弦值
  * @param d d 轴分量输出指针
  * @param q q 轴分量输出指针
  */
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q)
{
    *d = alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

/**
  * @brief 反 Park 变换（dq -> αβ）
  * @param d d 轴分量
  * @param q q 轴分量
  * @param sin_t 电角度正弦值
  * @param cos_t 电角度余弦值
  * @param alpha α 轴分量输出指针
  * @param beta β 轴分量输出指针
  */
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta)
{
    *alpha = d * cos_t - q * sin_t;
    *beta = d * sin_t + q * cos_t;
}

/**
  * @brief SVPWM 调制（圆形电压限幅 + 反 Clarke + 中点平移零序注入）
  * @param u_alpha α 轴目标电压 (V)
  * @param u_beta β 轴目标电压 (V)
  * @param vbus 直流母线电压 (V)
  * @param duty_margin 最大允许占空比裕度 [0, 1]
  * @param duty_a A 相占空比输出指针 [0, 1]
  * @param duty_b B 相占空比输出指针 [0, 1]
  * @param duty_c C 相占空比输出指针 [0, 1]
  * @retval true 正常调制；false 母线无效（含 NaN），已输出 0.5 零电压
  */
bool FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin,float *duty_a, float *duty_b, float *duty_c)
{
    /* 母线无效（含 NaN）时输出 0.5 零电压并通知调用方跳过后续补偿 */
    if (!(vbus > 1.0f))
    {
        *duty_a = 0.5f;
        *duty_b = 0.5f;
        *duty_c = 0.5f;
        return false;
    }

    /* 1. 圆形电压限幅，保持电压矢量方向不变 */
    float u_max = FOC_MaxPhaseVolt(vbus, duty_margin);
    float u_sq = u_alpha * u_alpha + u_beta * u_beta;
    if (u_sq > u_max * u_max)
    {
        float scale = u_max / sqrtf(u_sq);
        u_alpha *= scale;
        u_beta *= scale;
    }

    /* 2. 反 Clarke 得到三相目标相电压 */
    float ua = u_alpha;
    float ub = -0.5f * u_alpha + FOC_SQRT3_HALF * u_beta;
    float uc = -0.5f * u_alpha - FOC_SQRT3_HALF * u_beta;

    /* 3. 中点平移零序注入，生成等效七段式占空比 [0, 1] */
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
    float inv_vbus = 1.0f / vbus;
    *duty_a = 0.5f + (ua - u_mid) * inv_vbus;
    *duty_b = 0.5f + (ub - u_mid) * inv_vbus;
    *duty_c = 0.5f + (uc - u_mid) * inv_vbus;
    return true;
}
