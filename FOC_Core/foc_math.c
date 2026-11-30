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
  * @param  rad 输入任意弧度角度
  * @retval 规约后的角度，范围 [0, 2π)
  * @note   通过整圈相减替代循环加减，跨多圈时效率远高于循环法，适合高速旋转场景
  */
float FOC_WrapAngle(float rad)
{
    /* 计算完整的圈数（向零取整） */
    int32_t turns = (int32_t)(rad * FOC_INV_TWO_PI);

    /* 减去整圈角度，得到 [-2π, 2π) 范围内的余数 */
    float angle = rad - (float)turns * FOC_TWO_PI;

    /* 修正到 [0, 2π) 区间 */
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
  * @param  theta 输入弧度角度
  * @param  sin_t 输出：正弦值
  * @param  cos_t 输出：余弦值
  * @note   嵌入式高性能实现，比标准库 sinf/cosf 快数倍，精度满足电机控制需求。
  *         核心思路：将全周角折叠到 [-π/4, π/4]，用泰勒展开计算，再按象限映射符号
  */
void FOC_SinCos(float theta, float *sin_t, float *cos_t)
{
    /* 计算象限索引：每 π/2 为一个象限，四舍五入得到整数象限编号 */
    int32_t q = (int32_t)(theta * FOC_TWO_OVER_PI + 0.5f);

    /* 折叠到 [-π/4, π/4] 区间，减小泰勒展开的误差 */
    float x = theta - (float)q * FOC_HALF_PI;
    float x2 = x * x;

    /* 四阶泰勒展开计算折叠角的正弦、余弦值 */
    float s = x * (1.0f + x2 * (-0.16666667f + x2 * (0.00833333f - 0.00019841f * x2)));
    float c = 1.0f + x2 * (-0.5f + x2 * (0.04166667f - 0.00138889f * x2));

    /* 根据象限编号低两位，映射回真实的正弦、余弦值（利用三角恒等变换） */
    switch ((uint32_t)q & 3U)
    {
        case 0U:
            /* 第0象限：sin=s, cos=c */
            *sin_t = s;
            *cos_t = c;
            break;

        case 1U:
            /* 第1象限：sin=cos, cos=-sin（角度+π/2） */
            *sin_t = c;
            *cos_t = -s;
            break;

        case 2U:
            /* 第2象限：sin=-s, cos=-c（角度+π） */
            *sin_t = -s;
            *cos_t = -c;
            break;

        default:
            /* 第3象限：sin=-cos, cos=s（角度+3π/2） */
            *sin_t = -c;
            *cos_t = s;
            break;
    }
}

/**
  * @brief  Clark 变换：三相静止 ABC → 两相静止 αβ（等幅值变换）。
  * @param  ia A 相电流/电压
  * @param  ib B 相电流/电压
  * @param  i_alpha 输出：α 轴分量
  * @param  i_beta 输出：β 轴分量
  * @note   利用三相和为 0（ia+ib+ic=0），仅需两相采样即可完成变换，节省硬件资源。
  *         公式推导：ic = -ia-ib，代入标准 Clark 公式化简得到本实现
  */
void FOC_Clarke(float ia, float ib, float *i_alpha, float *i_beta)
{
    *i_alpha = ia;
    *i_beta = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

/**
  * @brief  Park 变换：两相静止 αβ → 两相旋转 dq。
  * @param  alpha α 轴分量
  * @param  beta β 轴分量
  * @param  sin_t 电角度正弦值
  * @param  cos_t 电角度余弦值
  * @param  d 输出：d 轴分量（直轴，与转子磁场同向）
  * @param  q 输出：q 轴分量（交轴，与转子磁场垂直）
  * @note   是 FOC 电流环的核心变换，将交流量转换为直流量便于 PI 控制
  */
void FOC_Park(float alpha, float beta, float sin_t, float cos_t, float *d, float *q)
{
    *d = alpha * cos_t + beta * sin_t;
    *q = -alpha * sin_t + beta * cos_t;
}

/**
  * @brief  反 Park 变换：两相旋转 dq → 两相静止 αβ。
  * @param  d d 轴分量
  * @param  q q 轴分量
  * @param  sin_t 电角度正弦值
  * @param  cos_t 电角度余弦值
  * @param  alpha 输出：α 轴分量
  * @param  beta 输出：β 轴分量
  * @note   电流环 PI 输出的 dq 电压通过此变换转为 αβ 电压，送入 SVPWM 生成 PWM
  */
void FOC_InvPark(float d, float q, float sin_t, float cos_t, float *alpha, float *beta)
{
    *alpha = d * cos_t - q * sin_t;
    *beta = d * sin_t + q * cos_t;
}

/**
  * @brief  SVPWM（缓存参数版）：七段式中点平移，免扇区判断。
  * @param  u_alpha α 轴电压指令 (V)
  * @param  u_beta β 轴电压指令 (V)
  * @param  mod 调制预计算参数（由 FOC_ModulationInit 生成）
  * @param  da 输出：A 相占空比（0~1，中心 0.5）
  * @param  db 输出：B 相占空比
  * @param  dc 输出：C 相占空比
  * @retval 圆形限幅缩放系数：未饱和返回 1.0f，饱和返回 (0, 1)，母线或输入非法返回 0.0f
  * @note   20kHz 快环使用本接口，母线相关常量已预计算，节省中断耗时
  */
float FOC_SVPWM_Cached(float u_alpha, float u_beta, const FOC_Modulation_t *mod, float *da, float *db, float *dc)
{
    /* 母线无效保护：三相同置中点，等效零电压输出 */
    if (!(mod->inv_vbus > 0.0f))
    {
        *da = *db = *dc = 0.5f;
        return 0.0f;
    }

    /* 非法浮点数保护：输出 NAN 交由上层故障处理 */
    float u_sq = u_alpha * u_alpha + u_beta * u_beta;
    if (!isfinite(u_sq))
    {
        *da = *db = *dc = NAN;
        return 0.0f;
    }

    /* 1. 圆形电压限幅：超出调制极限时按比例缩回 */
    float sat_scale = 1.0f;
    if (u_sq > mod->u_max_sq)
    {
        sat_scale = mod->u_max / sqrtf(u_sq);
        u_alpha *= sat_scale;
        u_beta *= sat_scale;
    }

    /* 2. 反 Clarke 变换得到三相电压 */
    float ua = u_alpha;
    float ub = -0.5f * u_alpha + FOC_SQRT3_HALF * u_beta;
    float uc = -0.5f * u_alpha - FOC_SQRT3_HALF * u_beta;

    /* 3. 求三相电压最大值和最小值 */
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

    /* 4. 零序电压注入（中点平移，等效七段式 SVPWM） */
    float u_mid = 0.5f * (u_hi + u_lo);

    /* 5. 电压转换为占空比 */
    float inv_vbus = mod->inv_vbus;
    *da = 0.5f + (ua - u_mid) * inv_vbus;
    *db = 0.5f + (ub - u_mid) * inv_vbus;
    *dc = 0.5f + (uc - u_mid) * inv_vbus;

    return sat_scale;
}

/**
  * @brief  SVPWM（即时参数版）：保留原接口，方便独立测试或其他模块调用。
  * @param  u_alpha α 轴电压指令 (V)
  * @param  u_beta β 轴电压指令 (V)
  * @param  vbus 母线电压 (V)
  * @param  duty_margin 占空比裕量（0~0.5）
  * @param  da 输出：A 相占空比
  * @param  db 输出：B 相占空比
  * @param  dc 输出：C 相占空比
  * @retval 圆形限幅缩放系数，同 FOC_SVPWM_Cached()
  * @note   正式 20kHz 快环使用 Cached 接口，本接口每次调用现算调制参数
  */
float FOC_SVPWM(float u_alpha, float u_beta, float vbus, float duty_margin, float *da, float *db, float *dc)
{
    FOC_Modulation_t mod = FOC_ModulationInit(vbus, duty_margin);
    return FOC_SVPWM_Cached(u_alpha, u_beta, &mod, da, db, dc);
}

/**
  * @brief  初始化 SVPWM 调制预计算参数。
  * @param  vbus 母线电压 (V)
  * @param  duty_margin 占空比裕量（0~0.5），预留死区、采样窗口
  * @retval 调制参数结构体；母线非法（非有限值或 <1V）时返回全零结构体
  */
FOC_Modulation_t FOC_ModulationInit(float vbus, float duty_margin)
{
    FOC_Modulation_t mod = {0};

    /* 母线电压非法时返回全零，Cached 接口检测到 inv_vbus=0 会输出安全中点 */
    if (!isfinite(vbus) || vbus < 1.0f)
    {
        return mod;
    }

    mod.inv_vbus = 1.0f / vbus;
    mod.u_max = FOC_MaxPhaseVolt(vbus, duty_margin);
    mod.u_max_sq = mod.u_max * mod.u_max;

    /* 磁链辨识电压饱和阈值：限幅基础上再留 5% 裕度 */
    float flux_limit = 0.95f * mod.u_max;
    mod.flux_limit_sq = flux_limit * flux_limit;

    return mod;
}