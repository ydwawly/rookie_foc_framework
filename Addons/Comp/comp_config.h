/**
  * @file comp_config.h
  * @brief 进阶补偿总控台（通用 FOC 补偿 + 本板实测标定参数）
  * @note 1. 仅在 motor_config.h 中 FOC_ENABLE_COMP = 1 时生效；
  *       2. 更换驱动板/电机/编码器时，先关闭“本板专属调优”3 项，通用 4 项按需启用。
  */

#ifndef COMP_CONFIG_H
#define COMP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* 1. 通用 FOC 补偿开关（任意电机与驱动板均可复用） */
#define COMP_CURRENT_FF_EN 1 /*!< 交叉解耦与反电势前馈 */
#define COMP_ANGLE_DELAY_EN 1 /*!< 控制与 PWM 延时角度超前 */
#define COMP_PIR_6TH_EN 1 /*!< 6 次电谐波 SOGI 准谐振器（抑制 5/7 次相电流谐波） */
#define COMP_DEADTIME_EN 1 /*!< 逆变器死区折线补偿 */

/* 2. 本板专属调优开关（仅针对 JF-探索者 V1.1 + TYI-4008 + VCE2755Q，换硬件请置 0） */
#define COMP_SPEED_SCHED_EN 1 /*!< 低速高刚度增益调度 */
#define COMP_SPEED_H36_EN 1 /*!< VCE2755Q 编码器 36 阶测速净化 */
#define COMP_COGGING_FF_EN 1 /*!< 双频段齿槽转矩 LUT + 库仑摩擦前馈 */

/* 3. 控制与 PWM 延时超前参数 */
#define COMP_ANGLE_DELAY_S 52.0e-6f /*!< InvPark 到 PWM 中心等效延时 (s) */

/* 4. 6 次电谐波 SOGI 准谐振器参数 */
#define COMP_PIR_KR 1.5f /*!< 谐振峰值增益 (V/A) */
#define COMP_PIR_WC_RAD_S 31.4f /*!< 谐振半带宽 ωc = 2π·5 Hz (rad/s) */
#define COMP_PIR_MAX_V 0.8f /*!< 单轴谐振电压输出限幅 (V) */
#define COMP_PIR_LEAD_S 150.0e-6f /*!< 6 次谐波相位超前时间 (s) */
#define COMP_PIR_MIN_LO_RPM 15.0f /*!< 低速淡入起点 (rpm) */
#define COMP_PIR_MIN_HI_RPM 30.0f /*!< 低速满权重转速 (rpm) */
#define COMP_PIR_MAX_LO_RPM 1500.0f /*!< 高速淡出起点 (rpm) */
#define COMP_PIR_MAX_HI_RPM 2000.0f /*!< 高速完全退出转速 (rpm) */

/* 5. 逆变器死区折线拐点：相电流 (A) -> 有效死区时间 (ns)，横坐标须严格递增
 *    换新板改用单拐点斜坡时，只需写成 { 0.0f, 0.15f } 和 { 0.0f, 600.0f } */
#define COMP_DEADTIME_CURR_A { 0.0f, 0.040f, 0.085f, 0.280f } /*!< 死区折线电流拐点 (A) */
#define COMP_DEADTIME_TIME_NS { 0.0f, 440.0f, 565.0f, 620.0f } /*!< 死区折线时间拐点 (ns) */
#define COMP_DEADTIME_OL_LPF_HZ 2.0f /*!< 开环模式重构相电流方向用的低通截止频率 (Hz) */

/* 6. 本板专属调优参数（仅由 comp_board.c 使用） */
#define COMP_SPEED_LOW_KP 0.028f /*!< 速度模式低速段速度环比例增益 (A/rpm) */
#define COMP_SPEED_LOW_KI 1.00f /*!< 速度模式低速段速度环积分增益 (A/(rpm·s)) */
#define COMP_SPEED_LOW_TAU_S 0.002f /*!< 速度模式低速段测速低通时间常数 (s) */
#define COMP_POS_LOW_KP 0.018f /*!< 位置模式低速段内环比例增益，提升相位裕度抑制 70 Hz 微振 (A/rpm) */
#define COMP_POS_LOW_KI 1.00f /*!< 位置模式低速段内环积分增益 (A/(rpm·s)) */
#define COMP_POS_LOW_TAU_S 0.001f /*!< 位置模式低速段测速低通时间常数 (s) */
#define COMP_SPEED_SCHED_LO_RPM 15.0f /*!< 低速高刚度保持上限 (rpm) */
#define COMP_SPEED_SCHED_HI_RPM 35.0f /*!< 退回默认增益终点 (rpm) */

#define COMP_H36_AMP0_RAD 0.0021886f /*!< 36 阶静态幅值基数 (rad) */
#define COMP_H36_AMP_K_RAD_RPM 1.675516e-6f /*!< 36 阶随速幅值斜率 (rad/rpm) */
#define COMP_H36_PHASE_RAD 0.948912f /*!< 36 阶静态初相 (rad) */
#define COMP_H36_LEAD_S 0.000157f /*!< 36 阶动态相位超前 (s) */
#define COMP_H36_FADE_LO_RPM 15.0f /*!< 淡入起点 (rpm) */
#define COMP_H36_FADE_HI_RPM 35.0f /*!< 满权重起点 (rpm) */

#define COMP_COGGING_LEAD_S 0.001f /*!< 齿槽查表相位超前 (s) */
#define COMP_COGGING_FRIC_A 0.1571f /*!< 库仑静摩擦前馈电流 (A) */
#define COMP_COGGING_DEADBAND_RPM 0.2f /*!< 摩擦前馈零速死区 (rpm) */
#define COMP_COGGING_FF_MAX_A 0.75f /*!< 齿槽与摩擦前馈总限幅 (A) */
#define COMP_COGGING_LO_FADE_LO_RPM 250.0f /*!< 低频表 (1~24 阶) 淡出起点 (rpm) */
#define COMP_COGGING_LO_FADE_HI_RPM 450.0f /*!< 低频表完全退出转速 (rpm) */
#define COMP_COGGING_HI_FADE_LO_RPM 60.0f /*!< 高频表 (25~128 阶) 淡出起点 (rpm) */
#define COMP_COGGING_HI_FADE_HI_RPM 120.0f /*!< 高频表完全退出转速 (rpm) */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_CONFIG_H */
