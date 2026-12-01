/**
  ******************************************************************************
  * @file    sensorless_ctrl.h
  * @brief   真无感闭环控制插件对外接口（预牵引 → 对齐 → I/F 主动阻尼强拖 → 无扰切闭环）。
  *          + 20kHz 快环：推进四段状态机、刷新 m->target_id/iq 与换相电角度、失步保护
  *          + 1kHz  慢环：闭环态下运行独立无感 PI（含 200ms 过渡阻尼退坡）
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_SENSORLESS_CTRL_H
#define ROOKIE_FOC_FRAMEWORK_SENSORLESS_CTRL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
typedef enum
{
    SL_STATE_IDLE = 0, /*!< 空闲未激活 */
    SL_STATE_PRE_KICK, /*!< 阶段 0：90° 电角预牵引（80ms），破除 180° 死点 */
    SL_STATE_ALIGN, /*!< 阶段 1：0° 电角 d 轴对齐（220ms），建立已知初始角 */
    SL_STATE_IF_RAMP, /*!< 阶段 2：I/F 主动阻尼强拖加速 + 锁相监测 */
    SL_STATE_CLOSED /*!< 阶段 3：真无感闭环运行 + id 淡出 + 失步监护 */
} SensorlessState_t;

typedef struct
{
    volatile SensorlessState_t state; /*!< 当前无感状态机阶段 */
    float dir; /*!< 启动方向 (+1.0f 或 -1.0f) */
    float if_rpm; /*!< I/F 阶段当前拖动转速 (rpm) */
    float if_theta; /*!< I/F 阶段当前合成电角度 [0, 2π) (rad) */
    float id_cmd; /*!< 当前 d 轴电流给定 (A) */
    float handoff_angle_deg; /*!< 切入瞬间功角 (if_theta - active.theta) (度) */
    uint32_t tick; /*!< 阶段计时器 (20kHz tick) */
    uint16_t lock_ticks; /*!< 锁相条件连续达标计数 */
    uint16_t stall_ticks; /*!< 闭环失步连续计数 */
    PID_t pid_speed; /*!< 独立无感速度环 PI */
} SensorlessCtrl_t;

/* Exported variables --------------------------------------------------------*/
extern SensorlessCtrl_t sensorless;

/* Exported functions --------------------------------------------------------*/
void Sensorless_Init(void);
void Sensorless_Reset(void);
bool Sensorless_Start(Motor_t *m);
bool Sensorless_IsClosedLoop(void);
bool Sensorless_FastTick(Motor_t *m, float i_alpha, float i_beta, float *out_elec_angle);
void Sensorless_SlowTick(Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_SENSORLESS_CTRL_H */