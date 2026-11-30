/**
  ******************************************************************************
  * @file    motor_config.h
  * @brief   电机系统全局配置（唯一参数入口）。
  *          分区组织，按需修改：
  *           + 1. 板级硬件参数（换驱动板时修改）
  *           + 2. 电机本体参数（换电机时修改）
  *           + 3. 控制器默认参数
  *           + 4. 物理级安全保护阈值
  *           + 5. 进阶功能开关与插件参数
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H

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

/* 3. 控制器默认参数 ----------------------------------------------------------*/
#define CURRENT_LOOP_BW_HZ 1000.0f /*!< 电流环目标带宽 (Hz) */
#define MOTOR_MAX_CURRENT_A 3.0f /*!< 正常闭环最大目标电流 (A) */
#define MOTOR_MAX_SPEED_RPM 300.0f /*!< 最大目标机械转速 (rpm) */
#define MOTOR_OPENLOOP_MAX_V 1.2f /*!< 开环测试最大允许电压 (V) */

/* 测速滤波与速度/位置环默认参数（保守起步值，安全无超调） */
#define SPEED_LPF_TAU_S 0.005f /*!< 差分测速一阶低通时间常数 (s) */
#define SPEED_ACCEL_RPM_S 500.0f /*!< 速度目标斜坡加速度 (rpm/s) */
#define SPEED_LOOP_KP 0.015f /*!< 速度环比例增益 (A / rpm) */
#define SPEED_LOOP_KI 0.15f /*!< 速度环积分增益 (A / (rpm·s)) */
#define POS_LOOP_KP 60.0f /*!< 位置环比例增益 (rpm / rad) */
#define POS_MAX_SPEED_RPM 120.0f /*!< 位置环允许输出的最大转速 (rpm) */

/* 4. 物理级安全保护阈值（对标商业关节电机，只保留必要物理保护） ----------------*/
#define PROTECT_CURRENT_MAX_A 12.0f /*!< 硬件过流关断阈值 (A) */
#define PROTECT_VBUS_MIN_V 18.0f /*!< 母线欠压阈值 (V) */
#define PROTECT_VBUS_MAX_V 30.0f /*!< 母线过压阈值 (V) */
#define PROTECT_ENC_TIMEOUT_MS 5U /*!< 编码器失联超时 (ms) */

/* 5. 进阶功能开关与插件参数 --------------------------------------------------*/
#define ENABLE_FLUX_OBSERVER 0 /*!< 磁链观测器开关（阶段一保持 0，让核心代码最纯粹） */
#define ENABLE_DEBUG_VOFA 1 /*!< 1: 开启 USART3 JustFloat 波形发送 */

/* ---- 零位校准插件 ---- */
#define ENABLE_CALIB_ZERO 1 /*!< 1: 启用新手一键零位与方向校准插件 */
#define CALIB_CURRENT_A 1.50f /*!< 校准吸合目标电流 (A) */
#define CALIB_MAX_VOLT_V 2.00f /*!< 校准安全电压上限 (V) */

/* ---- 死区补偿插件 ---- */
#define ENABLE_DEADTIME_COMP 1 /*!< 1: 启用逆变器死区电压补偿 */
#define DEADTIME_COMP_NS 640.0f /*!< 等效死区补偿时间 (ns) */
#define DEADTIME_ZERO_BAND_A 0.07f /*!< 过零平滑半宽 (A) */
#define DEADTIME_OL_LPF_HZ 2.0f /*!< 开环旋转坐标系 dq 电流低通截止频率 (Hz，建议 1.5~2.0) */

/* ---- RL 自动辨识插件 ---- */
#define ENABLE_IDENTIFY_RL 1 /*!< 1: 启用单文件 Rs / Ld / Lq 自动辨识 */
#define ID_RL_CURRENT_LIMIT_A 6.0f /*!< 辨识软件限流 (A) */
#define ID_RS_I1_A 0.8f /*!< Rs 第一档测试电流 (A) */
#define ID_RS_I2_A 2.0f /*!< Rs 第二档测试电流 (A) */
#define ID_RS_SLEW_V_S 2.0f /*!< Rs 寻流升压斜率 (V/s) */
#define ID_RS_MAX_V 3.0f /*!< Rs 测试电压上限 (V) */
#define ID_LS_V 1.2f /*!< Ld/Lq 1kHz 无偏置方波幅值 (V) */
#define ID_LS_MAX_MOVE_RAD 0.045f /*!< 注入期间允许的最大转子微动 (rad) */

/* ---- 电机补偿槽位（按需填参开启，默认 0 零开销） ---- */
#define ENABLE_ENC_LINEARIZE 0 /*!< 槽位 1: 编码器 1+2 阶谐波线性化 */
#define COMP_ENC_H1_AMP_DEG 0.406f /*!< 1 阶幅值 (度) */
#define COMP_ENC_H1_PHASE_DEG (-34.7f) /*!< 1 阶相位 (度) */
#define COMP_ENC_H2_AMP_DEG 0.881f /*!< 2 阶幅值 (度) */
#define COMP_ENC_H2_PHASE_DEG (-163.3f) /*!< 2 阶相位 (度) */

#define ENABLE_SPEED_HARM_COMP 0 /*!< 槽位 2: 测速高阶谐波修正 */
#define COMP_SPD_HARM_ORDER 36.0f /*!< 谐波阶次 */
#define COMP_SPD_HARM_AMP_RAD 0.004075f /*!< 谐波幅值 (rad) */
#define COMP_SPD_HARM_PHASE_RAD (-0.160570f) /*!< 谐波相位 (rad) */
#define COMP_SPD_HARM_OFFSET_S (-0.000335f) /*!< 速度相位偏移 (s) */
#define COMP_SPD_FADE_START_RPM 15.0f /*!< 淡入起始转速 (rpm) */
#define COMP_SPD_FADE_END_RPM 35.0f /*!< 淡入结束转速 (rpm) */

#define ENABLE_COGGING_COMP 0 /*!< 槽位 3: 摩擦 + 齿槽前馈总开关 */
#define COMP_FRICTION_A 0.122f /*!< 库仑摩擦前馈电流 (A) */
#define ENABLE_COGGING_LUT 0 /*!< 1: 启用 Addons/cogging_table.h 查表 */
#define COMP_COGGING_LUT_SIZE 1024U /*!< 齿槽表点数（与数组长度一致） */
#define COMP_COGGING_LEAD_S 0.001f /*!< 查表超前时间 (s) */

/* ---- 永磁磁链自动辨识插件（双速差分法） ---- */
#define ENABLE_IDENTIFY_FLUX 1 /*!< 1: 启用永磁磁链自动辨识 */
#define ID_FLUX_RPM_LOW 170.0f /*!< 低速测量点转速 (rpm) */
#define ID_FLUX_RPM_HIGH 310.0f /*!< 高速测量点转速 (rpm) */
#define ID_FLUX_SPEED_LIMIT_RPM 360.0f /*!< 辨识过程转速上限 (rpm) */
#define ID_FLUX_ID_BIAS_A 1.0f /*!< d 轴偏置电流 (A)，增强弱磁差分信号 */
#define ID_FLUX_MIN_WB 0.0002f /*!< 磁链结果合理下限 (Wb) */
#define ID_FLUX_MAX_WB 0.5000f /*!< 磁链结果合理上限 (Wb) */
#define ID_FLUX_STOP_RPM 10.0f /*!< 启动前近静止判定阈值 (rpm) */

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_H */