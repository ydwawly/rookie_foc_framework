/**
  ******************************************************************************
  * @file    obs_sensorless.h
  * @brief   无感观测器统一调度层对外接口。
  *          职责与具体算法解耦：
  *           + 统一定义电机参数输入 ObsMotorParams_t 与观测输出 ObsOut_t
  *           + 维护 2 拍有效电压延迟管线、饱和电压重构、I/F 死区重构与真值对齐
  *           + 按 OBS_ACTIVE_TYPE / OBS_SHADOW_TYPE 在编译期路由具体算法文件
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_OBS_SENSORLESS_H
#define ROOKIE_FOC_FRAMEWORK_OBS_SENSORLESS_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
struct Motor_s;

/**
  * @brief 传给所有独立观测器的统一电机参数
  */
typedef struct
{
    float rs; /*!< 定子相电阻 Rs (Ω) */
    float lq; /*!< q 轴电感 Lq (H) */
    float psi_f; /*!< 永磁体磁链 ψf (Wb) */
    float dt; /*!< 观测器运行周期 (s) */
    uint8_t pole_pairs; /*!< 电机极对数 */
} ObsMotorParams_t;

/**
  * @brief 所有观测器统一对外输出的标准结果（上层控制与 VOFA 只认此结构）
  */
typedef struct
{
    float theta; /*!< 估计电角度 [0, 2π) (rad) */
    float omega_e_int; /*!< 平滑积分电角速度 (rad/s)，供电流环前馈解耦 */
    float omega_e; /*!< 全量电角速度 (rad/s) */
    float speed_rpm; /*!< 估计机械转速 (rpm)，供无感速度环 PI */
    float err_rad; /*!< 影子模式电角误差 wrap_pi(theta - true_elec) (rad) */
    float signal_mag; /*!< 核心信号幅值（磁链为 |ψa| Wb，SMO 为 |e_hat| V） */
    bool handoff_ok; /*!< 满足 I/F 切入闭环的信号健康判据 */
    bool signal_ok; /*!< 满足闭环维持的信号有效判据（false 触发失步计时） */
} ObsOut_t;

/**
  * @brief 调度层统一观测对象（Live Watch / VOFA+ 一屏直读）
  */
typedef struct
{
    float true_elec; /*!< 编码器真实电角度 [0, 2π) (rad)，用于同拍误差对齐 */
    float u_pipe_a[2]; /*!< 2 拍有效电压延迟管线 α 轴 (V) */
    float u_pipe_b[2]; /*!< 2 拍有效电压延迟管线 β 轴 (V) */
    ObsOut_t active; /*!< 主算法实时输出 */
    ObsOut_t shadow; /*!< 可选影子对比算法实时输出 */
} Observer_t;

/* Exported variables --------------------------------------------------------*/
extern Observer_t observer; /*!< 全局观测输出对象 */

/* Exported inline accessors -------------------------------------------------*/
static inline const ObsOut_t *Obs_GetActive(void)
{
    return &observer.active;
}

static inline const ObsOut_t *Obs_GetShadow(void)
{
    return &observer.shadow;
}

/* Exported functions --------------------------------------------------------*/
void Obs_Init(const struct Motor_s *m);
void Obs_SyncParams(const struct Motor_s *m);
void Obs_Reset(const struct Motor_s *m);
void Obs_Preset(float init_theta, float i_alpha, float i_beta);
void Obs_Update(const struct Motor_s *m, float i_alpha, float i_beta);
void Obs_PushVoltage(const struct Motor_s *m, float u_ctrl_a, float u_ctrl_b, float sat_scale);

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_OBS_SENSORLESS_H */