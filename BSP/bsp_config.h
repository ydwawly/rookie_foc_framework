/**
  * @file  bsp_config.h
  * @brief 板级硬件参数配置（JF-探索者 V1.1，STM32G474RBT6 + VCE2755Q）
  * @note  更换驱动板、采样电阻、分压电路或编码器时修改本文件
  */

#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* PWM 载波与同步采样触发时序 */
#define BSP_PWM_FREQ_HZ 20000.0f /*!< TIM8 载波频率 (Hz) */
#define BSP_FAST_LOOP_DT (1.0f / BSP_PWM_FREQ_HZ) /*!< 20 kHz 快环周期 (s) */
#define BSP_PWM_DUTY_MIN 0.10f /*!< 占空比下限，保留低边电流采样窗口 */
#define BSP_PWM_DUTY_MAX 0.93f /*!< 占空比上限 */
#define BSP_PWM_DUTY_MARGIN (BSP_PWM_DUTY_MAX - 0.5f) /*!< 占空比上限相对 50% 中点的裕度 */
#define BSP_ENC_TRIG_CCR4 2800U /*!< TIM8_CH4 编码器预触发比较值（波峰前约 8.53 us） */
#define BSP_ADC_TRIG_CCR5 4180U /*!< TIM8_CH5 下降沿双 ADC 注入触发比较值 */

/* 模拟前端物理换算 */
#define BSP_ADC_VREF 3.26f /*!< 实测 VDDA/VREF+ 基准电压 (V) */
#define BSP_ADC_MAX_CODE 4095.0f /*!< 12-bit ADC 满量程码值 */

/* 三低边 5 mΩ 采样电阻 + COS722MR 10 倍差分放大 */
#define BSP_SHUNT_OHM 0.005f /*!< 相电流采样电阻阻值 (Ω) */
#define BSP_AMP_GAIN 10.0f /*!< 电流采样运放差分增益 */
#define BSP_ADC_CURR_SCALE (BSP_ADC_VREF / (BSP_ADC_MAX_CODE * BSP_SHUNT_OHM * BSP_AMP_GAIN)) /*!< 相电流换算系数 (A/LSB) */
#define BSP_IA_SIGN (1.0f) /*!< A 相电流方向符号 */
#define BSP_IB_SIGN (1.0f) /*!< B 相电流方向符号 */
#define BSP_IC_SIGN (1.0f) /*!< C 相电流方向符号 */

/* 母线电压分压：R83 = 100 kΩ，R86 = 4.7 kΩ */
#define BSP_VBUS_R_HIGH 100000.0f /*!< 母线分压上臂电阻 (Ω) */
#define BSP_VBUS_R_LOW 4700.0f /*!< 母线分压下臂电阻 (Ω) */
#define BSP_VBUS_DIV_RATIO ((BSP_VBUS_R_HIGH + BSP_VBUS_R_LOW) / BSP_VBUS_R_LOW) /*!< 母线分压倒数比 */
#define BSP_ADC_VBUS_SCALE ((BSP_ADC_VREF / BSP_ADC_MAX_CODE) * BSP_VBUS_DIV_RATIO) /*!< 母线换算系数 (V/LSB) */

/* MOS 温度 NTC：10 kΩ 上拉 + 10 kΩ@25 ℃ NTC (B = 3380 K) */
#define BSP_NTC_PULLUP_OHM 10000.0f /*!< NTC 上拉分压电阻 (Ω) */
#define BSP_NTC_R25_OHM 10000.0f /*!< NTC 25 ℃ 标称阻值 (Ω) */
#define BSP_NTC_BETA 3380.0f /*!< NTC 材料 B 值 (K) */

/* 板级传感器校准参数（未标定新板：增益微调置 1.0f，线性化开关置 0） */
#define BSP_IB_GAIN_CORR 0.997421f /*!< B 相电流通道实测增益校正系数 */
#define BSP_IC_GAIN_CORR 1.011353f /*!< C 相电流通道实测增益校正系数 */

#ifndef BSP_ENC_LINEARIZE_EN
#define BSP_ENC_LINEARIZE_EN 1 /*!< 编码器 1+2+8 阶谐波线性化开关：1 启用，0 直通 */
#endif /* BSP_ENC_LINEARIZE_EN */

#define BSP_ENC_H1_COS_RAD (-0.00073717f) /*!< 编码器 1 阶偏心误差余弦系数 (rad) */
#define BSP_ENC_H1_SIN_RAD (-0.00228374f) /*!< 编码器 1 阶偏心误差正弦系数 (rad) */
#define BSP_ENC_H2_COS_RAD (-0.00311947f) /*!< 编码器 2 阶椭圆误差余弦系数 (rad) */
#define BSP_ENC_H2_SIN_RAD (-0.00084197f) /*!< 编码器 2 阶椭圆误差正弦系数 (rad) */
#define BSP_ENC_H8_COS_RAD (-0.00016883f) /*!< 编码器 8 阶芯片静态误差余弦系数 (rad) */
#define BSP_ENC_H8_SIN_RAD (-0.00260207f) /*!< 编码器 8 阶芯片静态误差正弦系数 (rad) */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_CONFIG_H */
