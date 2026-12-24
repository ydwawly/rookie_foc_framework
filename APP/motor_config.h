/**
  * @file motor_config.h
  * @brief 应用层电机配置（功能开关 / 本体参数 / 三环增益 / 保护阈值）
  * @note 1. 首次上手建议保持双开关为 0，先跑通纯净经典三环 FOC；
  *       2. 更换电机时优先核对电机本体参数，首次上电先用模式 0（开环）核对极对数与方向；
  *       3. 进阶补偿的细分标定参数统一放在 Addons/Comp/comp_config.h。
  */

#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* 1. 可插拔功能模块开关（0 = 纯净教学基线，1 = 启用对应插件） */
#define FOC_ENABLE_COMP 0 /*!< 进阶补偿：死区 / 延时超前 / 解耦前馈 / 测速净化 / 齿槽 / 调度 */
#define FOC_ENABLE_CALIB 0 /*!< 静态参数辨识：电零位 / Rs / Ld / Lq（cmd_enable = 3 触发） */

/* 2. 电机本体参数（当前默认：TYI-4008 云台电机） */
#define MOTOR_POLE_PAIRS 7U /*!< 极对数 */
#define MOTOR_ENCODER_SIGN (1) /*!< 编码器方向符号 (+1 或 -1) */
#define MOTOR_ELEC_ZERO_RAD 5.897974f /*!< 电角度零位偏移 (rad) */
#define MOTOR_RS_OHM 0.199060f /*!< 相电阻 Rs (Ω) */
#define MOTOR_LD_H 47.629e-6f /*!< d 轴电感 Ld (H) */
#define MOTOR_LQ_H 77.308e-6f /*!< q 轴电感 Lq (H) */
#define MOTOR_FLUX_WB 0.002560f /*!< 永磁体磁链 ψf (Wb) */

/* 3. 控制节拍、三环增益与运行限幅 */
#define SLOW_LOOP_DT 0.001f /*!< 1 kHz 外环周期 (s)，由 20 kHz 快环 20 分频驱动 */

/* 电流环采用离散 Z 域零极点对消自动整定 */
#define CURRENT_LOOP_BW_HZ 1000.0f /*!< 电流环期望带宽 (Hz) */
#define MOTOR_MAX_CURRENT_A 3.0f /*!< 闭环最大相电流给定 (A) */
#define MOTOR_MAX_SPEED_RPM 650.0f /*!< 速度模式最大目标转速 (rpm) */
#define MOTOR_OPENLOOP_MAX_V 2.0f /*!< 开环强拖最大电压限幅 (V) */

/* 速度环与位置环增益 */
#define SPEED_LPF_TAU_S 0.005f /*!< 1 kHz 差分测速一阶低通时间常数 (s) */
#define SPEED_ACCEL_RPM_S 500.0f /*!< 速度指令斜坡加速度 (rpm/s) */
#define SPEED_LOOP_KP 0.015f /*!< 速度环比例增益 (A/rpm) */
#define SPEED_LOOP_KI 0.15f /*!< 速度环积分增益 (A/(rpm·s)) */
#define POS_LOOP_KP 300.0f /*!< 位置环比例增益 (rpm/rad) */
#define POS_MAX_SPEED_RPM 120.0f /*!< 位置环输出限速 (rpm) */

/* 4. 物理保护阈值 */
#define PROTECT_CURRENT_MAX_A 15.0f /*!< 20 kHz 软过流立即关断阈值 (A)，硬件跳闸 19.6 A */
#define PROTECT_VBUS_MIN_V 18.0f /*!< 1 kHz 母线欠压阈值 (V) */
#define PROTECT_VBUS_MAX_V 36.0f /*!< 1 kHz 母线过压阈值 (V)，硬件跳闸 40.1 V */
#define PROTECT_OVERSPEED_RPM 900.0f /*!< 机械超速阈值 (rpm) */
#define PROTECT_TEMP_MAX_C 65.0f /*!< 1 kHz MOS 过温阈值 (℃) */
#define PROTECT_ENC_TIMEOUT_MS 5U /*!< 1 kHz 编码器失联超时 (ms) */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* MOTOR_CONFIG_H */
