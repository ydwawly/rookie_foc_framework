/**
  ******************************************************************************
  * @file    ladrc.h
  * @brief   通用一阶线性自抗扰控制器 (LADRC) 对外接口。
  *          采用离散 Current-ESO 极点配置，量纲无关，可供速度环/电流环直接复用：
  *           + 参数初始化与状态复位
  *           + 单步计算（含输出限幅与饱和回灌）
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_LADRC_H
#define ROOKIE_FOC_FRAMEWORK_LADRC_H

#ifdef __cplusplus
extern "C" {
#endif

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 一阶 LADRC 控制器实例（与 PID_t 一致，每个控制环各持有一份）
  */
typedef struct
{
    float wc; /*!< 控制器带宽 ωc (rad/s) */
    float wo; /*!< 观测器带宽 ωo (rad/s) */
    float b0; /*!< 控制增益 b0（与 ref/fb 同量纲，如速度环为 (rpm/s)/A，电流环为 (A/s)/V） */
    float inv_b0; /*!< 1/b0 缓存，免运行时除法 */
    float l1; /*!< Current-ESO 状态校正增益 1 - β^2 */
    float l2; /*!< Current-ESO 扰动校正增益 (1 - β)^2 / dt */
    float out_limit; /*!< 对称输出限幅 [-out_limit, +out_limit] */

    float z1; /*!< 观测器估计输出状态（如速度环直接为 rpm） */
    float z2; /*!< 观测器估计总扰动（等效扰动控制量 = -z2 * inv_b0） */
    float u_prev; /*!< 上一拍有效控制量（已扣除外加前馈且含饱和） */
    float output; /*!< 本周期最终输出（已限幅） */
} LADRC_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup LADRC_Exported_Functions LADRC 对外接口
  * @brief    函数详细说明见 ladrc.c 定义处
  * @{
  */
void LADRC_Init(LADRC_t *c, float wc, float wo, float b0, float out_limit, float dt);
void LADRC_Reset(LADRC_t *c, float init_fb);
float LADRC_Step(LADRC_t *c, float ref, float fb, float dt);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_LADRC_H */