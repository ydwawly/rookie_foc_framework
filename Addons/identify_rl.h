/**
  ******************************************************************************
  * @file    identify_rl.h
  * @brief   电机 Rs / Ld / Lq 参数自动辨识对外接口。
  *          静止状态下完成三类参数测量：
  *           + 相电阻 Rs：两档电流两点法（ΔU/ΔI），消去固定系统误差
  *           + d/q 轴电感：1kHz 双极性方波注入 + 基波 DFT + ZOH 模型反推
  *           + 全程软过流、转子微动、超时保护
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_IDENTIFY_RL_H
#define ROOKIE_FOC_FRAMEWORK_IDENTIFY_RL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/
/** @defgroup IDENTIFY_RL_Rs_Timing 相电阻 Rs 测量时序参数
  * @brief    20kHz 时钟：20 tick = 1ms
  * @{
  */
#define RL_RS_SETTLE_TICKS 2000U /*!< 单档电流稳态等待时长：100ms，等待电感暂态完全消退 */
#define RL_RS_AVG_TICKS 512U /*!< 稳态均值采样点数：25.6ms，多点平均抑制采样噪声 */
#define RL_RS_RAMP_TIMEOUT 40000U /*!< 单档升压寻流超时保护：2s，防止电机开路等异常卡死 */
/**
  * @}
  */

/** @defgroup IDENTIFY_RL_Ls_Timing 电感 Ls 测量时序参数
  * @{
  */
#define RL_REST_TICKS 2000U /*!< 注入前零电压休止时长：100ms，等待残余电流衰减归零 */
#define RL_REST_MAX_TICKS 6000U /*!< 休止最长等待时长：300ms，超时判定电流异常 */
#define RL_LS_PERIOD 20U /*!< 方波单周期采样点数：20kHz 采样 / 1kHz 方波 = 20 点/周期 */
#define RL_LS_WARM_TICKS (RL_LS_PERIOD * 10U) /*!< 热身周期数：10 个周期(10ms)，跳过注入初始暂态 */
#define RL_LS_FIT_TICKS (RL_LS_PERIOD * 60U) /*!< 有效统计周期数：60 个周期(60ms)，提升信噪比 */
#define RL_LS_TOTAL_TICKS (RL_LS_WARM_TICKS + RL_LS_FIT_TICKS) /*!< 注入阶段总时长 */
/**
  * @}
  */

/* Exported functions --------------------------------------------------------*/
/** @defgroup IDENTIFY_RL_Exported_Functions RL 辨识对外接口
  * @brief    函数详细说明见 identify_rl.c 定义处
  * @{
  */
bool IdentifyRL_Start(Motor_t *m);
void IdentifyRL_Abort(Motor_t *m);
bool IdentifyRL_FastTick(const Motor_t *m, float *u_alpha, float *u_beta);
void IdentifyRL_Process(Motor_t *m);
CalibStatus_t IdentifyRL_GetStatus(void);
void IdentifyRL_GetResult(float *rs, float *ld, float *lq);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_IDENTIFY_RL_H */