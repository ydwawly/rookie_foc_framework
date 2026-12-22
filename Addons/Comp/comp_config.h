/**
  * @file comp_config.h
  * @brief 进阶补偿总控台（逐项独立开关与标定参数）
  * @note 1. 仅在 motor_config.h 中 FOC_ENABLE_COMP = 1 时生效；
  *       2. 更换驱动板/电机/编码器时，先全部置 0，按需逐项打开验证。
  */

#ifndef COMP_CONFIG_H
#define COMP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* 1. 进阶补偿分项开关（1 = 启用，0 = 关闭） */
#define COMP_DEADTIME_EN 1 /*!< 占空比层：逆变器死区非线性补偿 */
#define COMP_CURRENT_FF_EN 1 /*!< 电压层：dq 轴交叉解耦与永磁反电势前馈 */
#define COMP_ANGLE_DELAY_EN 1 /*!< 电压层：控制与 PWM 延时角度超前旋转 */
#define COMP_VOLT_CIRCLE_EN 1 /*!< 电压层：合成电压矢量等比例圆限幅 */
#define COMP_SPEED_SCHED_EN 1 /*!< 速度输入：低速高刚度至中高速平滑增益调度 */
#define COMP_COGGING_FF_EN 1 /*!< 速度输出：双频段齿槽 LUT 与库仑摩擦前馈 */
#define COMP_ACCEL_FF_EN 0 /*!< 速度输出：速度斜坡加速度惯量前馈 */
#define COMP_SPEED_H36_EN 1 /*!< 速度输入：VCE2755Q 编码器 36 阶测速净化 */
#define COMP_PIR_6TH_EN 1 /*!< 电压层：dq 轴并联 6 次电谐波 SOGI 准谐振器 */

/* 2. 死区补偿参数（1 = 实测三段凹折线，0 = 通用单拐点斜坡） */
#define COMP_DT_USE_3SEG 1 /*!< 1: 使用三段折线；0: 使用通用单拐点 */

/* 模式 0（新板通用）：只需填死区时间与过零拐点电流 */
#define COMP_DT_SIMPLE_NS 600.0f /*!< 预驱芯片死区时间 (ns) */
#define COMP_DT_SIMPLE_KNEE_A 0.15f /*!< 过零过渡区拐点电流 (A)，必须 > 0 */

/* 模式 1（凹三段拐点，须满足 I1 < I2 < I3 且斜率严格递减） */
#define COMP_DT_I1_A 0.040f /*!< 段 1/2 拐点电流 (A) */
#define COMP_DT_I2_A 0.085f /*!< 段 2/3 拐点电流 (A) */
#define COMP_DT_I3_A 0.280f /*!< 饱和拐点电流 (A) */
#define COMP_DT_T1_NS 440.0f /*!< 段 1 终点死区时间 (ns) */
#define COMP_DT_T2_NS 565.0f /*!< 段 2 终点死区时间 (ns) */
#define COMP_DT_T3_NS 620.0f /*!< 饱和死区时间 (ns) */
#define COMP_DT_OL_LPF_HZ 2.0f /*!< 开环模式重构相电流方向用的低通截止频率 (Hz) */

/* 3. 控制与 PWM 延时角度超前参数 */
#define COMP_ANGLE_DELAY_S 52.0e-6f /*!< InvPark 与 PWM 中心等效延时超前时间 (s) */

/* 4. 低速高刚度至中高速平滑退回调度参数（15 -> 35 rpm 线性过渡） */
#define COMP_SPEED_LOW_KP 0.028f /*!< 低速段速度环比例增益 (A/rpm) */
#define COMP_SPEED_LOW_KI 0.45f /*!< 低速段速度环积分增益 (A/(rpm·s)) */
#define COMP_SPEED_LOW_TAU_S 0.002f /*!< 低速段测速低通时间常数 (s) */
#define COMP_SPEED_SCHED_LO_RPM 15.0f /*!< 保持低速高刚度的上限转速 (rpm) */
#define COMP_SPEED_SCHED_HI_RPM 35.0f /*!< 完全退回默认中高速增益的转速 (rpm) */

/* 5. 双频段齿槽 LUT 与摩擦前馈参数（配套 cogging_table.h） */
#define COMP_COGGING_LEAD_S 0.001f /*!< 齿槽查表相位超前时间 (s) */
#define COMP_COGGING_FRIC_A 0.1571f /*!< 库仑静摩擦前馈电流 (A) */
#define COMP_COGGING_DEADBAND_RPM 0.2f /*!< 摩擦前馈零速死区，防零速颤振 (rpm) */
#define COMP_COGGING_FF_MAX_A 0.75f /*!< 齿槽与摩擦前馈总限幅 (A) */
#define COMP_COGGING_LO_FADE_LO_RPM 250.0f /*!< 低频表 (1~24 阶) 淡出起点 (rpm) */
#define COMP_COGGING_LO_FADE_HI_RPM 450.0f /*!< 低频表完全退出转速 (rpm) */
#define COMP_COGGING_HI_FADE_LO_RPM 60.0f /*!< 高频表 (25~128 阶) 淡出起点 (rpm) */
#define COMP_COGGING_HI_FADE_HI_RPM 120.0f /*!< 高频表完全退出转速 (rpm) */

/* 6. 速度斜坡加速度惯量前馈参数（iq_acc = K_acc * d(vel_ref)/dt） */
#define COMP_ACCEL_FF_GAIN 0.0f /*!< 惯量前馈增益 (A/(rpm/s)) */
#define COMP_ACCEL_FF_MAX_A 0.50f /*!< 加速度前馈电流限幅 (A) */

/* 7. VCE2755Q 36 阶测速净化参数（仅作用于 1 kHz 测速） */
#define COMP_H36_AMP0_RAD 0.0021886f /*!< 36 阶静态幅值基数 (rad) */
#define COMP_H36_AMP_K_RAD_RPM 1.675516e-6f /*!< 36 阶随速幅值斜率 (rad/rpm) */
#define COMP_H36_PHASE_RAD 0.948912f /*!< 36 阶静态初相 (rad) */
#define COMP_H36_LEAD_S 0.000157f /*!< 36 阶动态相位超前 (s) */
#define COMP_H36_FADE_LO_RPM 15.0f /*!< 淡入起点转速 (rpm) */
#define COMP_H36_FADE_HI_RPM 35.0f /*!< 满权重起点转速 (rpm) */

/* 8. 6 次电谐波 SOGI 准谐振器参数（并联在电流环 PI 旁，抑制 5/7 次谐波） */
#define COMP_PIR_KR 1.5f /*!< 谐振峰值增益 (V/A) */
#define COMP_PIR_WC_RAD_S 31.4f /*!< 谐振半带宽 ωc = 2π·5 Hz (rad/s) */
#define COMP_PIR_MAX_V 0.8f /*!< 单轴谐振电压输出限幅 (V) */
#define COMP_PIR_LEAD_S 150.0e-6f /*!< 6 次谐波等效相位超前时间 (s) */
#define COMP_PIR_MIN_LO_RPM 15.0f /*!< 低速淡入起点转速 (rpm) */
#define COMP_PIR_MIN_HI_RPM 30.0f /*!< 低速满权重转速 (rpm) */
#define COMP_PIR_MAX_LO_RPM 1500.0f /*!< 高速淡出起点转速 (rpm) */
#define COMP_PIR_MAX_HI_RPM 2000.0f /*!< 高速完全退出转速 (rpm) */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_CONFIG_H */
