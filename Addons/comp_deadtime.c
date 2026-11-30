/**
  ******************************************************************************
  * @file    comp_deadtime.c
  * @brief   逆变器死区电压补偿实现。
  *          补偿量 Vdt = Vbus * (Tdt / Ts)，方向由相电流极性决定，
  *          过零窄带内线性平滑过渡，防止换向抖动。
  * @note    闭环固定用 (Id_ref, Iq_ref) 反 Park 得到参考相电流判极性（无噪声、无相移）；
  *          开环对按 θ_ol Park 后的实测 (id, iq) 做 1.5~2 Hz 一阶低通，再反 Park 判极性。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "comp_deadtime.h"
#include "motor_config.h"
#include "foc_math.h"

#if ENABLE_DEADTIME_COMP

/* Private variables ---------------------------------------------------------*/
/* 开环调试模式：旋转坐标系实测 dq 电流一阶低通状态 */
static float ol_id_lpf = 0.0f; /*!< d 轴电流低通状态 */
static float ol_iq_lpf = 0.0f; /*!< q 轴电流低通状态 */

/* Private define ------------------------------------------------------------*/
#define DEADTIME_INV_BAND (1.0f / DEADTIME_ZERO_BAND_A) /*!< 过零平滑半宽的倒数，预计算免每拍除法 */

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  过零平滑符号函数：|i| >= 阈值输出 ±1，死区窄带内线性过渡防换向抖动。
  * @param  current 相电流 (A)
  * @retval 平滑方向系数 [-1, +1]
  */
static inline float SmoothSign(float current)
{
    return FOC_Clamp(current * DEADTIME_INV_BAND, -1.0f, 1.0f);
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  复位开环模式 dq 电流低通滤波状态（停机或重新使能时调用）。
  * @retval None
  */
void CompDeadtime_Reset(void)
{
    ol_id_lpf = 0.0f;
    ol_iq_lpf = 0.0f;
}

/**
  * @brief  逆变器死区电压补偿：向 (u_alpha, u_beta) 叠加补偿矢量。
  * @param  m 电机结构体指针（只读）
  * @param  id_ref 已限幅的 d 轴电流给定 (A)，开环模式下忽略
  * @param  iq_ref 已限幅的 q 轴电流给定 (A)，开环模式下忽略
  * @param  sin_t 当前电角度正弦值
  * @param  cos_t 当前电角度余弦值
  * @param  u_alpha 输入输出：α 轴电压指令 (V)
  * @param  u_beta 输入输出：β 轴电压指令 (V)
  * @retval None
  */
void CompDeadtime_Apply(const Motor_t *m, float id_ref, float iq_ref, float sin_t, float cos_t, float *u_alpha, float *u_beta)
{
    float i_alpha, i_beta;

    /* 1. 生成用于判极性的无噪声、无稳态相移 αβ 电流矢量 */
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        /* m->id / m->iq 已在快环中按开环电角 θ_ol 完成 Clarke + Park。
           旋转坐标系下基波为直流量，1.5~2 Hz 低通可滤除噪声与谐波且不引入稳态相移 */
        const float wc = FOC_TWO_PI * DEADTIME_OL_LPF_HZ;
        const float alpha = (wc * FAST_LOOP_DT) / (1.0f + wc * FAST_LOOP_DT);

        ol_id_lpf += alpha * (m->id - ol_id_lpf);
        ol_iq_lpf += alpha * (m->iq - ol_iq_lpf);

        FOC_InvPark(ol_id_lpf, ol_iq_lpf, sin_t, cos_t, &i_alpha, &i_beta);
    }
    else
    {
        /* 闭环：直接使用快环已限幅的 (id_ref, iq_ref) 反 Park 判极性 */
        ol_id_lpf = 0.0f;
        ol_iq_lpf = 0.0f;

        FOC_InvPark(id_ref, iq_ref, sin_t, cos_t, &i_alpha, &i_beta);
    }

    /* 2. 反 Clarke 得到三相参考电流，取平滑方向系数 [-1, +1] */
    float ia = i_alpha;
    float ib = -0.5f * i_alpha + FOC_SQRT3_HALF * i_beta;
    float ic = -0.5f * i_alpha - FOC_SQRT3_HALF * i_beta;

    float sa = SmoothSign(ia);
    float sb = SmoothSign(ib);
    float sc = SmoothSign(ic);

    /* 3. Clarke 合成方向矢量，乘以等效死区压降 Vdt = Vbus * (Tdt / Ts) */
    float dir_alpha = (2.0f / 3.0f) * (sa - 0.5f * sb - 0.5f * sc);
    float dir_beta = FOC_INV_SQRT3 * (sb - sc);
    float v_dt = m->vbus * (DEADTIME_COMP_NS * 1e-9f / FAST_LOOP_DT);

    *u_alpha += v_dt * dir_alpha;
    *u_beta += v_dt * dir_beta;
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：复位为空操作。
  */
void CompDeadtime_Reset(void)
{
}

/**
  * @brief 功能禁用：补偿为空操作，电压指令原样透传。
  */
void CompDeadtime_Apply(const Motor_t *m, float id_ref, float iq_ref, float sin_t, float cos_t, float *u_alpha, float *u_beta)
{
    (void)m;
    (void)id_ref;
    (void)iq_ref;
    (void)sin_t;
    (void)cos_t;
    (void)u_alpha;
    (void)u_beta;
}

#endif /* ENABLE_DEADTIME_COMP */