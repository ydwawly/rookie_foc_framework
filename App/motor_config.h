//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H
/* ============================================================================
 * 1. 板级硬件参数（换驱动板时修改这里）
 * ============================================================================ */
#define PWM_FREQ_HZ             20000.0f                 // PWM 与电流环频率 (Hz)
#define FAST_LOOP_DT            (1.0f / PWM_FREQ_HZ)     // 快环周期 50us (s)
#define SLOW_LOOP_DT            0.001f                   // 慢环周期 1ms (s)

#define PWM_DUTY_MIN            0.15f                    // 留足双低边采样窗口
#define PWM_DUTY_MAX            0.85f
// 电流采样：3.3V / 4095 / (5mΩ * 10倍运放)
#define ADC_VREF                3.3f
#define ADC_MAX_CODE            4095.0f
#define SHUNT_RESISTANCE_OHM    0.005f
#define CURRENT_AMP_GAIN        10.0f
#define ADC_CURRENT_SCALE       (ADC_VREF / (ADC_MAX_CODE * SHUNT_RESISTANCE_OHM * CURRENT_AMP_GAIN))
// 母线分压：100kΩ / 4.7kΩ
#define VBUS_R_HIGH_OHM         100000.0f
#define VBUS_R_LOW_OHM          4700.0f
#define ADC_VBUS_SCALE          (ADC_VREF / ADC_MAX_CODE * (VBUS_R_HIGH_OHM + VBUS_R_LOW_OHM) / VBUS_R_LOW_OHM)
// 电流采样极性（+1.0f 或 -1.0f）
#define ADC_IA_SIGN             (1.0f)
#define ADC_IC_SIGN             (1.0f)
/* ============================================================================
 * 2. 电机本体参数（换电机时修改这里）
 * ============================================================================ */
#define MOTOR_POLE_PAIRS        7U                       // 极对数
#define MOTOR_ENCODER_SIGN      (-1)                     // 编码器方向 (+1 或 -1)
#define MOTOR_ELEC_ZERO_RAD     3.74137672f              // 电角度零位 (rad)

#define MOTOR_RS_OHM            0.18108889f              // 相电阻 Rs (Ω)
#define MOTOR_LD_H              48.4707034e-6f           // d轴电感 Ld (H)
#define MOTOR_LQ_H              73.2842224e-6f           // q轴电感 Lq (H)
#define MOTOR_FLUX_WB           2.853e-3f                // 永磁体磁链 ψf (Wb)
/* ============================================================================
 * 3. 控制器默认参数
 * ============================================================================ */
#define CURRENT_LOOP_BW_HZ      1000.0f                  // 电流环目标带宽 (Hz)
#define MOTOR_MAX_CURRENT_A     3.0f                     // 正常闭环最大目标电流 (A)
#define MOTOR_MAX_SPEED_RPM     300.0f                   // 最大目标机械转速 (rpm)
#define MOTOR_OPENLOOP_MAX_V    1.2f                     // 开环测试最大允许电压 (V)
// 测速滤波与速度/位置环默认参数（保守起步值，安全无超调）
#define SPEED_LPF_TAU_S         0.005f                   // 差分测速一阶低通时间常数 (s)
#define SPEED_ACCEL_RPM_S       500.0f                   // 速度目标斜坡加速度 (rpm/s)
#define SPEED_LOOP_KP           0.015f                   // 速度环比例增益 (A / rpm)
#define SPEED_LOOP_KI           0.15f                    // 速度环积分增益 (A / (rpm·s))
#define POS_LOOP_KP             60.0f                    // 位置环比例增益 (rpm / rad)
#define POS_MAX_SPEED_RPM       120.0f                   // 位置环允许输出的最大转速 (rpm)
/* ============================================================================
 * 4. 物理级安全保护阈值（对标商业关节电机，只保留必要物理保护）
 * ============================================================================ */
#define PROTECT_CURRENT_MAX_A   12.0f                    // 硬件过流关断阈值 (A)
#define PROTECT_VBUS_MIN_V      18.0f                    // 母线欠压阈值 (V)
#define PROTECT_VBUS_MAX_V      30.0f                    // 母线过压阈值 (V)
#define PROTECT_ENC_TIMEOUT_MS  5U                       // 编码器失联超时 (ms)
/* ============================================================================
 * 5. 进阶功能开关（阶段一全部保持 0，让核心代码最纯粹）
 * ============================================================================ */
#define ENABLE_DEADTIME_COMP    0
#define ENABLE_COGGING_COMP     0
#define ENABLE_FLUX_OBSERVER    0
#define ENABLE_DEBUG_VOFA       1                        // 1: 开启 USART3 JustFloat 波形发送
#define ENABLE_CALIB_ZERO       1        // 1: 启用新手一键零位与方向校准插件
#define CALIB_CURRENT_A         1.50f    // 校准吸合目标电流 (A)
#define CALIB_MAX_VOLT_V        2.00f    // 校准安全电压上限 (V)
#endif //ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H