/**
  ******************************************************************************
  * @file    pid.h
  * @brief   通用 PI 控制器对外接口。
  *          提供带条件积分抗饱和的 PI 调节器，供电流环、速度环、位置环复用：
  *           + 参数初始化与状态复位
  *           + 单步 PI 计算（条件积分抗饱和 + 对称输出限幅）
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_PID_H
#define ROOKIE_FOC_FRAMEWORK_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* Exported types ------------------------------------------------------------*/
/**
  * @brief PI 控制器实例（每个控制环各持有一份）
  */
typedef struct
{
    float kp; /*!< 比例系数 */
    float ki; /*!< 积分系数（纯 P 控制如位置环时置 0） */
    float out_limit; /*!< 对称输出限幅 [-out_limit, +out_limit] */

    float integral; /*!< 积分状态 */
    float output; /*!< 本周期最终输出 */
} PID_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup PID_Exported_Functions PI 控制器对外接口
  * @brief    函数详细说明见 pid.c 定义处
  * @{
  */
void PID_Init(PID_t *pid, float kp, float ki, float out_limit);
void PID_Reset(PID_t *pid);
float PID_Step(PID_t *pid, float error, float dt);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_PID_H */