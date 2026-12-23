/**
  * @file foc_math.c
  * @brief FOC 核心数学库实现（平台无关，硬件加速通过 foc_port.h 注入）
  * @note 包含角度规约、正余弦、等幅值 Clarke/Park/反 Park 以及七段等效 SVPWM
  */

/* Includes */
#include "foc_math.h"
#include "foc_port.h"
#include <math.h>
#include <stdint.h>

/* 对外函数 */

/**
  * @brief 初始化数学库硬件加速外设（STM32G4 下初始化 CORDIC）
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
    /* 用整圈截断替代昂贵的 fmodf()，单精度 FPU 下仅需 1 次乘加 */
    int32_t turns = (int32_t)(rad * FOC_INV_TWO_PI);
    float angle = rad - (float)turns * FOC_TWO_PI;

    /* 处理负角与浮点舍入边界，保证结果严格落在 [0, 2π) */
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
    /* 硬件 CORDIC 与象限折叠均要求输入角落在 [0, 2π) */
    if (theta < 0.0f || theta >= FOC_TWO_PI)
    {
        theta = FOC_WrapAngle(theta);
    }

#if FOC_PORT_HAS_HW_SINCOS
    FOC_Port_SinCosWrapped(theta, sin_t, cos_t);
#else
    /* 1. 象限折叠：将 [0, 2π) 折算到 [-π/4, π/4] 区间，保证多项式全范围高精度 */
    int32_t q = (int32_t)(theta * FOC_TWO_OVER_PI + 0.5f);
    float x = theta - (float)q * FOC_HALF_PI;
    float x2 = x * x;

    /* 2. 7 阶/6 阶泰勒多项式近似 sin(x) 与 cos(x)（Horner 嵌套减少乘法次数） */
    float s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f - 0.00019841f * x2)));
    float c = 1.0f + x2 * (-0.5f + x2 * (0.04166667f - 0.00138889f * x2));

    /* 3. 按象限编号 q mod 4 还原符号与正余弦互换关系 */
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
  * @brief 等幅值 Clarke 变换（ABC 三相静止 -> αβ 两相静止）
  * @param ia A 相电流 (A)
  * @param ib B 相电流 (A)
  * @param i_alpha α 轴电流输出指针 (A)
  * @param i_beta β 轴电流输出指针 (A)
  * @note 基于星型绕组约束 ia + ib + ic = 0 化简：i_beta = (ib - ic)/√3 = (ia + 2·ib)/√3
  */
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta)
{
    *i_alpha = ia;
    *i_beta = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

/**
  * @brief Park 变换（αβ 两相静止 -> dq 两相旋转）
  * @param alpha α 轴分量
  * @param beta β 轴分量
  * @param sin_t 电角度正弦值
  * @param cos_t 电角度余弦值
  * @param d d 轴分量输出指针（励磁轴，与转子磁极对齐）
  * @param q q 轴分量输出指针（转矩轴，超前 d 轴 90°）
  */
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q)
{
    /* 将静止矢量顺时针旋转 -θ，投影到随转子同步旋转的 dq 坐标系 */
    *d = alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

/**
  * @brief 反 Park 变换（dq 两相旋转 -> αβ 两相静止）
  * @param d d 轴分量
  * @param q q 轴分量
  * @param sin_t 电角度正弦值
  * @param cos_t 电角度余弦值
  * @param alpha α 轴分量输出指针
  * @param beta β 轴分量输出指针
  */
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta)
{
    /* 将旋转坐标系电压指令逆时针旋转 +θ，还原到定子静止 αβ 坐标系 */
    *alpha = d * cos_t - q * sin_t;
    *beta = d * sin_t + q * cos_t;
}

/**
  * @brief SVPWM 调制（圆形电压限幅 + 反 Clarke + 中点平移零序注入）
  * @param u_alpha α 轴目标电压 (V)
  * @param u_beta β 轴目标电压 (V)
  * @param vbus 直流母线电压 (V)
  * @param duty_margin 最大允许占空比裕度 [0, 0.5]
  * @param duty_a A 相占空比输出指针 [0, 1]
  * @param duty_b B 相占空比输出指针 [0, 1]
  * @param duty_c C 相占空比输出指针 [0, 1]
  * @retval true 正常调制；false 母线无效（含 NaN），已输出 0.5 零电压
  */
bool FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin,
               float *duty_a, float *duty_b, float *duty_c)
{
    /* 母线异常（欠压或 NaN）时输出三相 50% 零矢量，并通知上层跳过死区补偿 */
    if (!(vbus > 1.0f))
    {
        *duty_a = 0.5f;
        *duty_b = 0.5f;
        *duty_c = 0.5f;
        return false;
    }

    /* 1. 圆形电压限幅：超出六边形内切圆时按比例等缩，只压幅值不偏转电压相位 */
    float u_max = FOC_MaxPhaseVolt(vbus, duty_margin);
    float u_sq = u_alpha * u_alpha + u_beta * u_beta;
    if (u_sq > u_max * u_max)
    {
        float scale = u_max / sqrtf(u_sq);
        u_alpha *= scale;
        u_beta *= scale;
    }

    /* 2. 反 Clarke：由两相静止电压 (u_alpha, u_beta) 合成三相相电压 (ua, ub, uc) */
    float ua = u_alpha;
    float ub = -0.5f * u_alpha + FOC_SQRT3_HALF * u_beta;
    float uc = -0.5f * u_alpha - FOC_SQRT3_HALF * u_beta;

    /* 3. 中点平移零序注入：三相同时减去 (max+min)/2，使高低桥臂开关对称居中；
          线电压差值保持不变，等效七段式 SVPWM，母线利用率较 SPWM 提升 15.47% */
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

    /* 归一化到 [0, 1] 占空比，0.5 对应零相电压 */
    *duty_a = 0.5f + (ua - u_mid) * inv_vbus;
    *duty_b = 0.5f + (ub - u_mid) * inv_vbus;
    *duty_c = 0.5f + (uc - u_mid) * inv_vbus;
    return true;
}
