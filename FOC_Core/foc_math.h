/**
  * @file foc_math.h
  * @brief FOC 核心数学库（正余弦 / Clarke / Park / InvPark / SVPWM）
  */

#ifndef FOC_MATH_H
#define FOC_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#define FOC_PI 3.14159265359f /*!< 圆周率 π */
#define FOC_TWO_PI 6.28318530718f /*!< 2π (rad) */
#define FOC_HALF_PI 1.57079632679f /*!< π/2 (rad) */
#define FOC_INV_TWO_PI 0.15915494309f /*!< 1/(2π) */
#define FOC_TWO_OVER_PI 0.63661977237f /*!< 2/π */
#define FOC_INV_SQRT3 0.57735026919f /*!< 1/√3 */
#define FOC_SQRT3_HALF 0.86602540378f /*!< √3/2 */

/* 限幅到 [lo, hi] */
static inline float FOC_Clamp(float x, float lo, float hi)
{
    if (x < lo)
    {
        return lo;
    }
    if (x > hi)
    {
        return hi;
    }
    return x;
}

/* 角度差归一化到 [-π, π]（适用于偏差小于一圈的差分计算） */
static inline float FOC_WrapPi(float rad)
{
    if (rad > FOC_PI)
    {
        rad -= FOC_TWO_PI;
    }
    if (rad < -FOC_PI)
    {
        rad += FOC_TWO_PI;
    }
    return rad;
}

/* 斜坡逼近：每拍最多向 target 移动 max_step */
static inline float FOC_RampTo(float cur, float target, float max_step)
{
    float diff = target - cur;

    if (diff > max_step)
    {
        return cur + max_step;
    }
    if (diff < -max_step)
    {
        return cur - max_step;
    }
    return target;
}

/* SVPWM 线性区最大相电压幅值（含 0.95 安全裕度） */
static inline float FOC_MaxPhaseVolt(float vbus, float duty_margin)
{
    return 2.0f * duty_margin * FOC_INV_SQRT3 * 0.95f * vbus;
}

void FOC_Math_Init(void);
float FOC_WrapAngle(float rad);
void FOC_SinCos(float theta, float *sin_t, float *cos_t);
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta);
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q);
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta);
bool FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin,
               float *duty_a, float *duty_b, float *duty_c);

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
