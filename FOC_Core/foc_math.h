/**
  ******************************************************************************
  * @file    foc_math.h
  * @brief   FOC 数学库对外接口。
  *          提供电机控制所需的常量、内联工具与核心变换函数：
  *           + 常用数学常量（π、√3 系列）
  *           + 内联工具：钳位、角度规约、斜坡过渡、最大相电压
  *           + 核心变换：角度规约、快速正余弦、Clarke/Park/反Park、SVPWM
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_FOC_MATH_H
#define ROOKIE_FOC_FRAMEWORK_FOC_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* Exported constants --------------------------------------------------------*/
#define FOC_PI 3.14159265359f /*!< 圆周率 π */
#define FOC_TWO_PI 6.28318530718f /*!< 2π */
#define FOC_HALF_PI 1.57079632679f /*!< π/2，90°电角度 */
#define FOC_INV_TWO_PI 0.15915494309f /*!< 1/(2π) */
#define FOC_TWO_OVER_PI 0.63661977237f /*!< 2/π */
#define FOC_INV_SQRT3 0.57735026919f /*!< 1/√3 */
#define FOC_SQRT3_HALF 0.86602540378f /*!< √3/2 */

/* Exported inline tools -----------------------------------------------------*/
/**
  * @brief  浮点数值钳位，将 x 限制在 [lo, hi] 区间内。
  */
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

/**
  * @brief  角度差规约到 [-π, π] 主值区间。
  */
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

/**
  * @brief  斜坡过渡函数：限制单步最大变化量，实现平滑过渡。
  */
static inline float FOC_RampTo(float current, float target, float max_step)
{
    float diff = target - current;
    if (diff > max_step)
    {
        return current + max_step;
    }
    if (diff < -max_step)
    {
        return current - max_step;
    }
    return target;
}

/**
  * @brief  计算 SVPWM 模式下最大可输出相电压幅值（含 0.95 安全裕度）。
  */
static inline float FOC_MaxPhaseVolt(float vbus, float duty_margin)
{
    return 2.0f * duty_margin * FOC_INV_SQRT3 * 0.95f * vbus;
}

/* Exported types ------------------------------------------------------------*/
/**
  * @brief SVPWM 调制预计算参数（母线电压相关常量缓存，避免 20kHz 重复除法）
  */
typedef struct
{
    float inv_vbus; /*!< 母线电压倒数 (1/V) */
    float u_max; /*!< 最大可输出相电压幅值 (V) */
    float u_max_sq; /*!< 最大相电压幅值平方，圆形限幅免开方比较用 */
} FOC_Modulation_t;

/* Exported functions --------------------------------------------------------*/
FOC_Modulation_t FOC_ModulationInit(float vbus, float duty_margin);
float FOC_WrapAngle(float rad);
void FOC_SinCos(float theta, float *sin_t, float *cos_t);
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta);
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q);
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta);
float FOC_SVPWM(float u_alpha, float u_beta, const FOC_Modulation_t *mod, float *da, float *db, float *dc);

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_FOC_MATH_H */