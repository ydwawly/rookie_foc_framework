//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_FOC_MATH_H
#define ROOKIE_FOC_FRAMEWORK_FOC_MATH_H

#define FOC_PI          3.14159265359f
#define FOC_TWO_PI      6.28318530718f
#define FOC_HALF_PI     1.57079632679f
#define FOC_INV_TWO_PI  0.15915494309f
#define FOC_TWO_OVER_PI 0.63661977237f
#define FOC_INV_SQRT3   0.57735026919f
#define FOC_SQRT3_HALF  0.86602540378f

/** @brief 将任意弧度规约到 [0, 2π)。 */
float FOC_WrapAngle(float rad);
/** @brief 20kHz 专用快速正余弦（象限归约多项式，比标准库 sinf/cosf 快数倍）。 */
void FOC_SinCos(float theta, float *sin_t, float *cos_t);
/** @brief 幅值不变 Clarke 变换：三相电流 (ia, ib) -> 静止两相 (i_alpha, i_beta)。 */
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta);
/** @brief Park 变换：静止两相 -> 随转子旋转的 (id, iq)。 */
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q);
/** @brief 反 Park 变换：旋转电压 (ud, uq) -> 静止电压 (u_alpha, u_beta)。 */
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta);
/**
 * @brief 圆形限幅 + 中点平移 SVPWM（等价于标准七段式 SVPWM）。
 * @param u_alpha, u_beta 目标静止坐标系电压 (V)
 * @param vbus            当前母线电压 (V)
 * @param duty_margin     占空比相对 0.5 的最大允许偏离（如 0.35 对应 0.15~0.85）
 * @param da, db, dc      输出三相 PWM 占空比 [0, 1]
 */
void FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin,float *da, float *db, float *dc);
#endif //ROOKIE_FOC_FRAMEWORK_FOC_MATH_H