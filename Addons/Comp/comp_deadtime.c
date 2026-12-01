/**
  ******************************************************************************
  * @file    comp_deadtime.c
  * @brief   逆变器死区电压补偿实现（两段折线过零平滑）。
  * @note    闭环用 (Id_ref, Iq_ref) 反 Park 判极性（无噪声、无相移）；
  *          开环对旋转系 (id, iq) 做 1.5~2 Hz 低通后反 Park 判极性。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "comp_deadtime.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include "sensorless_ctrl.h"

/* Private define ------------------------------------------------------------*/
#define DEADTIME_SLOPE1 (DEADTIME_K1 / DEADTIME_I1_A) /*!< 第一段斜率：0~I1 过零快升段 */
#define DEADTIME_SLOPE2 ((1.0f - DEADTIME_K1) / (DEADTIME_I2_A - DEADTIME_I1_A)) /*!< 第二段斜率：I1~I2 缓升过渡段 */
#define DEADTIME_DUTY_RATIO (DEADTIME_COMP_NS * 1e-9f / FAST_LOOP_DT) /*!< 死区时间占 PWM 周期比例（等效占空比误差） */
#define DEADTIME_OL_WC (FOC_TWO_PI * DEADTIME_OL_LPF_HZ) /*!< 开环 dq 电流低通角频率 (rad/s) */
#define DEADTIME_OL_ALPHA ((DEADTIME_OL_WC * FAST_LOOP_DT) / (1.0f + DEADTIME_OL_WC * FAST_LOOP_DT)) /*!< 开环一阶低通滤波系数 */

/* Exported functions (算法共用，始终编译) ------------------------------------*/

/**
  * @brief  两段折线过零平滑符号函数（供死区/无感/磁链辨识共用，零运行时除法）。
  * @note   第一象限示意（负电流奇对称）：
  *
  *         输出幅值
  *          1.0 |            ___________  (>= I2: 满补偿)
  *           K1 |    _______/             (I1~I2: 缓升过渡)
  *              |   /                     (0~I1:  过零快升防抖)
  *          0.0 +--+--------+-----------> |i|
  *              0  I1       I2
  */
float CompDeadtime_SmoothSign(float current)
{
    float abs_i = fabsf(current);
    float mag;

    if (abs_i >= DEADTIME_I2_A)
    {
        mag = 1.0f;
    }
    else if (abs_i <= DEADTIME_I1_A)
    {
        mag = abs_i * DEADTIME_SLOPE1;
    }
    else
    {
        mag = DEADTIME_K1 + (abs_i - DEADTIME_I1_A) * DEADTIME_SLOPE2;
    }

    return (current >= 0.0f) ? mag : -mag;
}

#if ENABLE_DEADTIME_COMP

static float ol_id_lpf = 0.0f;
static float ol_iq_lpf = 0.0f;

void CompDeadtime_Reset(void)
{
    ol_id_lpf = 0.0f;
    ol_iq_lpf = 0.0f;
}

void CompDeadtime_Apply(const Motor_t *m, float id_ref, float iq_ref, float sin_t, float cos_t, float *u_alpha, float *u_beta)
{
#if ENABLE_SENSORLESS
    if (m->mode == CTRL_MODE_SENSORLESS && !Sensorless_IsClosedLoop())
    {
        return;
    }
#endif

    float i_alpha, i_beta;
    if (m->mode == CTRL_MODE_OPENLOOP)
    {
        ol_id_lpf += DEADTIME_OL_ALPHA * (m->id - ol_id_lpf);
        ol_iq_lpf += DEADTIME_OL_ALPHA * (m->iq - ol_iq_lpf);
        FOC_InvPark(ol_id_lpf, ol_iq_lpf, sin_t, cos_t, &i_alpha, &i_beta);
    }
    else
    {
        FOC_InvPark(id_ref, iq_ref, sin_t, cos_t, &i_alpha, &i_beta);
    }

    float ia = i_alpha;
    float ib = -0.5f * i_alpha + FOC_SQRT3_HALF * i_beta;
    float ic = -0.5f * i_alpha - FOC_SQRT3_HALF * i_beta;

    float sign_a = CompDeadtime_SmoothSign(ia);
    float sign_b = CompDeadtime_SmoothSign(ib);
    float sign_c = CompDeadtime_SmoothSign(ic);

    float dir_alpha = (2.0f / 3.0f) * (sign_a - 0.5f * sign_b - 0.5f * sign_c);
    float dir_beta = FOC_INV_SQRT3 * (sign_b - sign_c);
    float u_deadtime = m->vbus * DEADTIME_DUTY_RATIO;

    *u_alpha += u_deadtime * dir_alpha;
    *u_beta += u_deadtime * dir_beta;
}

#else

void CompDeadtime_Reset(void)
{
}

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