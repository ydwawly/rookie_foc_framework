/**
  ******************************************************************************
  * @file    ladrc.c
  * @brief   通用一阶 LADRC 实现（离散 Current-ESO 极点配置）。
  *          + 预测：z1_bar = z1 + dt * (z2 + b0 * u_prev)
  *          + 校正：e = fb - z1_bar; z1 = z1_bar + l1 * e; z2 = z2 + l2 * e
  *          + 控制：u_ctrl = (wc * (ref - z1) - z2) / b0
  *          + 回灌：u_prev = Clamp(u_ctrl, ±out_limit)
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "ladrc.h"
#include <math.h>

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  对称限幅：将 x 限制在 [-limit, +limit] 区间内。
  * @param  x 输入值
  * @param  limit 对称限幅值
  * @retval 限幅后的值
  */
static float Clamp(float x, float limit)
{
    if (x > limit)
    {
        return limit;
    }

    if (x < -limit)
    {
        return -limit;
    }

    return x;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化一阶 LADRC：配置带宽、增益与限幅，预计算离散 ESO 系数。
  * @param  c 控制器实例指针
  * @param  wc 控制器带宽 ωc (rad/s)
  * @param  wo 观测器带宽 ωo (rad/s)
  * @param  b0 控制增益（与 ref/fb 同量纲）
  * @param  out_limit 对称输出限幅值
  * @param  dt 控制周期 (s)
  * @retval None
  */
void LADRC_Init(LADRC_t *c, float wc, float wo, float b0, float out_limit, float dt)
{
    c->wc = wc;
    c->wo = wo;
    c->b0 = (b0 > 1e-6f) ? b0 : 1.0f;
    c->inv_b0 = 1.0f / c->b0;
    c->out_limit = out_limit;

    /* 离散 ESO 极点配置：β = e^(-ωo·dt)，两级校正增益由 β 直接导出 */
    float safe_dt = (dt > 1e-6f) ? dt : 1e-3f;
    float beta = expf(-wo * safe_dt);
    float one_m_beta = 1.0f - beta;
    c->l1 = 1.0f - beta * beta;
    c->l2 = (one_m_beta * one_m_beta) / safe_dt;

    LADRC_Reset(c, 0.0f);
}

/**
  * @brief  复位观测器与输出状态（以当前反馈值初始化 z1，避免切入冲击）。
  * @param  c 控制器实例指针
  * @param  init_fb 初始反馈值（如当前转速）
  * @retval None
  */
void LADRC_Reset(LADRC_t *c, float init_fb)
{
    c->z1 = init_fb;
    c->z2 = 0.0f;
    c->u_prev = 0.0f;
    c->output = 0.0f;
}

/**
  * @brief  一阶 LADRC 单步计算。
  * @param  c 控制器实例指针
  * @param  ref 目标给定值
  * @param  fb 实际反馈值（速度环建议直喂 1kHz 原始差分速度）
  * @param  dt 控制周期 (s)
  * @retval 本周期总输出（已限幅）
  */
float LADRC_Step(LADRC_t *c, float ref, float fb, float dt)
{
    /* 1. Current-ESO 预测与校正 */
    float z1_bar = c->z1 + dt * (c->z2 + c->b0 * c->u_prev);
    float e_obs = fb - z1_bar;
    c->z1 = z1_bar + c->l1 * e_obs;

    /* 扰动估计限幅：防止观测器发散 */
    float z2_lim = 1.5f * c->b0 * c->out_limit;
    c->z2 = Clamp(c->z2 + c->l2 * e_obs, z2_lim);

    /* 2. 误差比例反馈 + 总扰动实时抵消 */
    float u_ctrl = (c->wc * (ref - c->z1) - c->z2) * c->inv_b0;

    /* 3. 输出限幅并回灌有效控制量（ESO 自动抗饱和） */
    c->output = Clamp(u_ctrl, c->out_limit);
    c->u_prev = c->output;

    return c->output;
}

