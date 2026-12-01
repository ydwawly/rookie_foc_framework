/**
  ******************************************************************************
  * @file    obs_sensorless.c
  * @brief   无感观测器统一调度层实现。
  *          管理 2 拍电压延迟管线、SVPWM 饱和有效电压重构、I/F 死区扣除与算法路由，
  *          具体观测算法完全隔离在 obs_flux.c / obs_smo.c 中。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "obs_sensorless.h"
#include "motor.h"
#include "motor_config.h"
#include "sensorless_ctrl.h"
#include "foc_math.h"
#include "comp_deadtime.h"
#include <math.h>
#include <string.h>

/* Exported variables --------------------------------------------------------*/
Observer_t observer;

/* Private define ------------------------------------------------------------*/
#define OBS_HAS_ACTIVE (OBS_ACTIVE_TYPE != OBS_TYPE_NONE) /*!< 是否启用主观测器 */
#define OBS_HAS_SHADOW ((OBS_SHADOW_TYPE != OBS_TYPE_NONE) && (OBS_SHADOW_TYPE != OBS_ACTIVE_TYPE)) /*!< 是否启用影子观测器（须与主算法不同，避免同算法重复运行） */
#define OBS_ANY_ENABLED (OBS_HAS_ACTIVE || OBS_HAS_SHADOW) /*!< 主/影子任一启用：决定编译真实实现还是零开销空桩 */

#define OBS_USE_FLUX ((OBS_ACTIVE_TYPE == OBS_TYPE_FLUX) || (OBS_HAS_SHADOW && (OBS_SHADOW_TYPE == OBS_TYPE_FLUX))) /*!< 主或影子用到磁链观测器时才编译 obs_flux */
#define OBS_USE_SMO ((OBS_ACTIVE_TYPE == OBS_TYPE_SMO) || (OBS_HAS_SHADOW && (OBS_SHADOW_TYPE == OBS_TYPE_SMO))) /*!< 主或影子用到滑模观测器时才编译 obs_smo */

#if OBS_USE_FLUX
#include "obs_flux.h"
#endif

#if OBS_USE_SMO
#include "obs_smo.h"
#endif

#if OBS_ANY_ENABLED

/* Private variables ---------------------------------------------------------*/
static bool obs_voltage_compensated[2]; /*!< 2 拍电压管线死区补偿标记 */

#if OBS_USE_FLUX
static FluxObs_t flux_obs;
#endif

#if OBS_USE_SMO
static SmoObs_t smo_obs;
#endif

/* Exported functions --------------------------------------------------------*/

void Obs_Init(const Motor_t *m)
{
    memset(&observer, 0, sizeof(observer));
    Obs_SyncParams(m);
    Obs_Reset(m);
}

void Obs_SyncParams(const Motor_t *m)
{
    if (!m)
    {
        return;
    }

    ObsMotorParams_t p = {
        .rs = (isfinite(m->rs) && m->rs > 1e-3f) ? m->rs : MOTOR_RS_OHM,
        .lq = (isfinite(m->lq) && m->lq > 1e-6f) ? m->lq : MOTOR_LQ_H,
        .psi_f = (isfinite(m->flux_linkage) && m->flux_linkage > 1e-5f) ? m->flux_linkage : MOTOR_FLUX_WB,
        .dt = FAST_LOOP_DT,
        .pole_pairs = (uint8_t)MOTOR_POLE_PAIRS
    };

#if OBS_USE_FLUX
    ObsFlux_SyncParams(&flux_obs, &p);
#endif

#if OBS_USE_SMO
    ObsSmo_SyncParams(&smo_obs, &p);
#endif
}

void Obs_Reset(const Motor_t *m)
{
    (void)m;

    obs_voltage_compensated[0] = false;
    obs_voltage_compensated[1] = false;
    observer.true_elec = 0.0f;
    observer.u_pipe_a[0] = observer.u_pipe_a[1] = 0.0f;
    observer.u_pipe_b[0] = observer.u_pipe_b[1] = 0.0f;

    memset(&observer.active, 0, sizeof(observer.active));
    memset(&observer.shadow, 0, sizeof(observer.shadow));

#if OBS_ACTIVE_TYPE == OBS_TYPE_FLUX
    ObsFlux_Reset(&flux_obs, &observer.active);
#elif OBS_ACTIVE_TYPE == OBS_TYPE_SMO
    ObsSmo_Reset(&smo_obs, &observer.active);
#endif

#if OBS_HAS_SHADOW
#if OBS_SHADOW_TYPE == OBS_TYPE_FLUX
    ObsFlux_Reset(&flux_obs, &observer.shadow);
#elif OBS_SHADOW_TYPE == OBS_TYPE_SMO
    ObsSmo_Reset(&smo_obs, &observer.shadow);
#endif
#endif
}

void Obs_Preset(float init_theta, float i_alpha, float i_beta)
{
#if OBS_ACTIVE_TYPE == OBS_TYPE_FLUX
    ObsFlux_Preset(&flux_obs, init_theta, i_alpha, i_beta, &observer.active);
#elif OBS_ACTIVE_TYPE == OBS_TYPE_SMO
    ObsSmo_Preset(&smo_obs, init_theta, i_alpha, i_beta, &observer.active);
#else
    (void)init_theta;
    (void)i_alpha;
    (void)i_beta;
#endif

#if OBS_HAS_SHADOW
#if OBS_SHADOW_TYPE == OBS_TYPE_FLUX
    ObsFlux_Preset(&flux_obs, init_theta, i_alpha, i_beta, &observer.shadow);
#elif OBS_SHADOW_TYPE == OBS_TYPE_SMO
    ObsSmo_Preset(&smo_obs, init_theta, i_alpha, i_beta, &observer.shadow);
#endif
#endif
}

/**
  * @brief  20kHz 观测器步进（全模式统一在 Clarke 变换后调用，消费 2 拍前电压）。
  */
void Obs_Update(const Motor_t *m, float i_alpha, float i_beta)
{
    if (m->state != MOTOR_STATE_RUN)
    {
        return;
    }

    float u_app_a = observer.u_pipe_a[0];
    float u_app_b = observer.u_pipe_b[0];

#if ENABLE_SENSORLESS
    /* 旧电压未做死区补偿（如 I/F 强拖阶段）时，按同一两段折线扣除硬件死区压降 */
    if (m->mode == CTRL_MODE_SENSORLESS && !obs_voltage_compensated[0])
    {
        float sign_a = CompDeadtime_SmoothSign(m->ia);
        float sign_b = CompDeadtime_SmoothSign(m->ib);
        float sign_c = CompDeadtime_SmoothSign(m->ic);
        float dir_alpha = (2.0f / 3.0f) * (sign_a - 0.5f * sign_b - 0.5f * sign_c);
        float dir_beta = FOC_INV_SQRT3 * (sign_b - sign_c);
        float u_deadtime = m->vbus * (DEADTIME_COMP_NS * 1e-9f / FAST_LOOP_DT);

        u_app_a -= u_deadtime * dir_alpha;
        u_app_b -= u_deadtime * dir_beta;
    }
#endif

    /* 编码器真值基准（仅用于影子误差统计，绝不参与无感控制） */
    float true_elec = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
    observer.true_elec = true_elec;

#if OBS_ACTIVE_TYPE == OBS_TYPE_FLUX
    ObsFlux_Step(&flux_obs, u_app_a, u_app_b, i_alpha, i_beta, FAST_LOOP_DT, &observer.active);
    observer.active.err_rad = FOC_WrapPi(observer.active.theta - true_elec);
#elif OBS_ACTIVE_TYPE == OBS_TYPE_SMO
    ObsSmo_Step(&smo_obs, u_app_a, u_app_b, i_alpha, i_beta, FAST_LOOP_DT, &observer.active);
    observer.active.err_rad = FOC_WrapPi(observer.active.theta - true_elec);
#endif

#if OBS_HAS_SHADOW
#if OBS_SHADOW_TYPE == OBS_TYPE_FLUX
    ObsFlux_Step(&flux_obs, u_app_a, u_app_b, i_alpha, i_beta, FAST_LOOP_DT, &observer.shadow);
    observer.shadow.err_rad = FOC_WrapPi(observer.shadow.theta - true_elec);
#elif OBS_SHADOW_TYPE == OBS_TYPE_SMO
    ObsSmo_Step(&smo_obs, u_app_a, u_app_b, i_alpha, i_beta, FAST_LOOP_DT, &observer.shadow);
    observer.shadow.err_rad = FOC_WrapPi(observer.shadow.theta - true_elec);
#endif
#endif
}

/**
  * @brief  重构定子有效电压（扣除 SVPWM 饱和削波）并压入 2 拍延迟管线。
  */
void Obs_PushVoltage(const Motor_t *m, float u_ctrl_a, float u_ctrl_b, float sat_scale)
{
    if (m->state != MOTOR_STATE_RUN)
    {
        return;
    }

    float u_eff_a, u_eff_b;
    if (sat_scale <= 0.0f)
    {
        u_eff_a = 0.0f;
        u_eff_b = 0.0f;
    }
    else if (sat_scale < 1.0f)
    {
        /* 饱和时 PWM 输出 sat_scale * u_svpwm，硬件死区压降仍为 (u_svpwm - u_ctrl)，
           定子有效电压 = u_ctrl - (1 - sat_scale) * u_svpwm */
        float clip = 1.0f - sat_scale;
        u_eff_a = u_ctrl_a - clip * m->u_alpha;
        u_eff_b = u_ctrl_b - clip * m->u_beta;
    }
    else
    {
        u_eff_a = u_ctrl_a;
        u_eff_b = u_ctrl_b;
    }

    /* 管线整体前移一拍 */
    observer.u_pipe_a[0] = observer.u_pipe_a[1];
    observer.u_pipe_b[0] = observer.u_pipe_b[1];

    obs_voltage_compensated[0] = obs_voltage_compensated[1];
#if ENABLE_DEADTIME_COMP && ENABLE_SENSORLESS
    obs_voltage_compensated[1] = (m->mode == CTRL_MODE_SENSORLESS) && Sensorless_IsClosedLoop();
#else
    obs_voltage_compensated[1] = false;
#endif

    observer.u_pipe_a[1] = u_eff_a;
    observer.u_pipe_b[1] = u_eff_b;
}

#else

/* Exported functions (功能全部关闭时的零开销空桩) ----------------------------*/
void Obs_Init(const Motor_t *m)
{
    (void)m;
    memset(&observer, 0, sizeof(observer));
}

void Obs_SyncParams(const Motor_t *m)
{
    (void)m;
}

void Obs_Reset(const Motor_t *m)
{
    (void)m;
}

void Obs_Preset(float init_theta, float i_alpha, float i_beta)
{
    (void)init_theta;
    (void)i_alpha;
    (void)i_beta;
}

void Obs_Update(const Motor_t *m, float i_alpha, float i_beta)
{
    (void)m;
    (void)i_alpha;
    (void)i_beta;
}

void Obs_PushVoltage(const Motor_t *m, float u_ctrl_a, float u_ctrl_b, float sat_scale)
{
    (void)m;
    (void)u_ctrl_a;
    (void)u_ctrl_b;
    (void)sat_scale;
}

#endif /* OBS_ANY_ENABLED */