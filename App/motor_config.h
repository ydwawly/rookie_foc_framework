/**
  ******************************************************************************
  * @file    motor_config.h
  * @brief   电机系统基础配置（新手唯一必看的参数入口）。
  *          分区组织，按需修改：
  *           + 0. 一键学习档位（新手推荐先选 1，读懂经典 FOC 后再升到 2 / 3）
  *           + 1. 板级硬件参数（换驱动板时修改）
  *           + 2. 电机本体参数（换电机时修改）
  *           + 3. 基础三环 PI 与物理安全限幅
  *           + 4. 上位机调试开关
  * @note    LADRC / 死区折线 / 无感观测器 / 自动辨识等专家微调宏均收在
  *          App/motor_config_adv.h 中，由本文件末尾自动引入。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H

/* 0. 学习档位一键切换 --------------------------------------------------------*/
#define FOC_PROFILE_BEGINNER 1 /*!< 1 档：纯经典三环 PI + 编码器（关 LADRC/死区/解耦/无感，最简入门） */
#define FOC_PROFILE_SENSORED 2 /*!< 2 档：有感高性能版（开 解耦 + 死区补偿 + 速度环 LADRC） */
#define FOC_PROFILE_FULL 3 /*!< 3 档：完整发布版（有感 + 已验收的真无感闭环，默认） */

#ifndef FOC_PROFILE
#define FOC_PROFILE FOC_PROFILE_FULL
#endif

/* 1. 板级硬件参数（换驱动板时修改这里） ---------------------------------------*/
#define PWM_FREQ_HZ 20000.0f /*!< PWM 与电流环频率 (Hz) */
#define FAST_LOOP_DT (1.0f / PWM_FREQ_HZ) /*!< 快环周期 50us (s) */
#define SLOW_LOOP_DT 0.001f /*!< 慢环周期 1ms (s) */

#define PWM_DUTY_MIN 0.15f /*!< 占空比下限：留足双低边采样窗口 */
#define PWM_DUTY_MAX 0.85f /*!< 占空比上限 */

/* 电流采样：3.3V / 4095 / (5mΩ * 10 倍运放) */
#define ADC_VREF 3.3f /*!< ADC 参考电压 (V) */
#define ADC_MAX_CODE 4095.0f /*!< ADC 满量程码值 */
#define SHUNT_RESISTANCE_OHM 0.005f /*!< 采样电阻阻值 (Ω) */
#define CURRENT_AMP_GAIN 10.0f /*!< 电流运放增益 */
#define ADC_CURRENT_SCALE (ADC_VREF / (ADC_MAX_CODE * SHUNT_RESISTANCE_OHM * CURRENT_AMP_GAIN)) /*!< 码值→电流换算系数 (A/LSB) */

/* 母线分压：100kΩ / 4.7kΩ */
#define VBUS_R_HIGH_OHM 100000.0f /*!< 母线分压上臂电阻 (Ω) */
#define VBUS_R_LOW_OHM 4700.0f /*!< 母线分压下臂电阻 (Ω) */
#define ADC_VBUS_SCALE (ADC_VREF / ADC_MAX_CODE * (VBUS_R_HIGH_OHM + VBUS_R_LOW_OHM) / VBUS_R_LOW_OHM) /*!< 码值→母线电压换算系数 (V/LSB) */

/* 电流采样极性（+1.0f 或 -1.0f） */
#define ADC_IA_SIGN (1.0f) /*!< A 相电流采样极性 */
#define ADC_IC_SIGN (1.0f) /*!< C 相电流采样极性 */

/* 2. 电机本体参数（换电机时修改这里） -----------------------------------------*/
#define MOTOR_POLE_PAIRS 7U /*!< 极对数 */
#define MOTOR_ENCODER_SIGN (-1) /*!< 编码器方向 (+1 或 -1) */
#define MOTOR_ELEC_ZERO_RAD 3.74137672f /*!< 电角度零位 (rad) */

#define MOTOR_RS_OHM 0.18108889f /*!< 相电阻 Rs (Ω) */
#define MOTOR_LD_H 48.4707034e-6f /*!< d 轴电感 Ld (H) */
#define MOTOR_LQ_H 73.2842224e-6f /*!< q 轴电感 Lq (H) */
#define MOTOR_FLUX_WB 2.5650e-3f /*!< 永磁体磁链 ψf (Wb) */

/* 3. 基础控制参数与安全保护阈值 -----------------------------------------------*/
#define CURRENT_LOOP_BW_HZ 1000.0f /*!< 电流环目标带宽 (Hz) */
#define MOTOR_MAX_CURRENT_A 3.0f /*!< 正常闭环最大目标电流 (A) */
#define MOTOR_MAX_SPEED_RPM 300.0f /*!< 最大目标机械转速 (rpm) */
#define MOTOR_OPENLOOP_MAX_V 1.2f /*!< 开环测试最大允许电压 (V) */

/* 经典三环 PI 与测速滤波默认参数（保守起步值，安全无超调） */
#define SPEED_LPF_TAU_S 0.005f /*!< 差分测速一阶低通时间常数 (s) */
#define SPEED_ACCEL_RPM_S 500.0f /*!< 速度目标斜坡加速度 (rpm/s) */
#define SPEED_LOOP_KP 0.015f /*!< 速度环比例增益 (A / rpm) */
#define SPEED_LOOP_KI 0.15f /*!< 速度环积分增益 (A / (rpm·s)) */
#define POS_LOOP_KP 60.0f /*!< 位置环比例增益 (rpm / rad) */
#define POS_MAX_SPEED_RPM 120.0f /*!< 位置环允许输出的最大转速 (rpm) */

/* 物理级安全保护阈值（对标商业关节电机，只保留必要物理保护） */
#define PROTECT_CURRENT_MAX_A 12.0f /*!< 硬件过流关断阈值 (A) */
#define PROTECT_VBUS_MIN_V 18.0f /*!< 母线欠压阈值 (V) */
#define PROTECT_VBUS_MAX_V 30.0f /*!< 母线过压阈值 (V) */
#define PROTECT_ENC_TIMEOUT_MS 5U /*!< 编码器失联超时 (ms) */

/* 4. VOFA+ 上位机调试波形 ----------------------------------------------------*/
#ifndef ENABLE_DEBUG_VOFA
#define ENABLE_DEBUG_VOFA 1 /*!< 1: 开启 USART3 JustFloat 波形发送 */
#endif
#ifndef VOFA_OBS_SHADOW_CH
#define VOFA_OBS_SHADOW_CH 0 /*!< 0=常规 FOC，1=影子观测器对比，2=无感调试（各 8 通道） */
#endif

/* 5. 按档位自动展开进阶开关，并引入专家微调参数 -------------------------------*/
#include "motor_config_adv.h"

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H */