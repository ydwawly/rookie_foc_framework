/**
  ******************************************************************************
  * @file    motor_config_adv.h
  * @brief   进阶功能开关映射与专家微调参数（新手入门阶段无需修改本文件）。
  *          由 App/motor_config.h 末尾自动包含，按 FOC_PROFILE 展开默认开关；
  *          所有功能开关均带 #ifndef 兜底，支持编译期单宏覆写（如 -DENABLE_SENSORLESS=0）。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_ADV_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_ADV_H

/* 0. 无感观测器类型枚举常量 ---------------------------------------------------*/
#define OBS_TYPE_NONE 0 /*!< 关闭观测器 */
#define OBS_TYPE_FLUX 1 /*!< 非线性有效磁链观测器 (Addons/Sensorless/obs_flux.c) */
#define OBS_TYPE_SMO 2 /*!< 滑模观测器 (Addons/Sensorless/obs_smo.c) */

/* 1. 按 FOC_PROFILE 自动展开进阶功能开关 --------------------------------------*/
#if FOC_PROFILE == FOC_PROFILE_BEGINNER

#ifndef ENABLE_CURRENT_DECOUPLE
#define ENABLE_CURRENT_DECOUPLE 0 /*!< 电流环 dq 前馈解耦开关 */
#endif
#ifndef ENABLE_BEMF_FF
#define ENABLE_BEMF_FF 0 /*!< 反电势前馈开关 */
#endif
#ifndef ENABLE_SPEED_LADRC
#define ENABLE_SPEED_LADRC 0 /*!< 速度环一阶 LADRC 开关 */
#endif
#ifndef ENABLE_DEADTIME_COMP
#define ENABLE_DEADTIME_COMP 0 /*!< 逆变器死区补偿开关 */
#endif
#ifndef OBS_ACTIVE_TYPE
#define OBS_ACTIVE_TYPE OBS_TYPE_NONE /*!< 主观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef OBS_SHADOW_TYPE
#define OBS_SHADOW_TYPE OBS_TYPE_NONE /*!< 影子对比观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef ENABLE_SENSORLESS
#define ENABLE_SENSORLESS 0 /*!< 真无感闭环启动开关 */
#endif

#elif FOC_PROFILE == FOC_PROFILE_SENSORED

#ifndef ENABLE_CURRENT_DECOUPLE
#define ENABLE_CURRENT_DECOUPLE 1 /*!< 电流环 dq 前馈解耦开关 */
#endif
#ifndef ENABLE_BEMF_FF
#define ENABLE_BEMF_FF 1 /*!< 反电势前馈开关 */
#endif
#ifndef ENABLE_SPEED_LADRC
#define ENABLE_SPEED_LADRC 1 /*!< 速度环一阶 LADRC 开关 */
#endif
#ifndef ENABLE_DEADTIME_COMP
#define ENABLE_DEADTIME_COMP 1 /*!< 逆变器死区补偿开关 */
#endif
#ifndef OBS_ACTIVE_TYPE
#define OBS_ACTIVE_TYPE OBS_TYPE_NONE /*!< 主观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef OBS_SHADOW_TYPE
#define OBS_SHADOW_TYPE OBS_TYPE_NONE /*!< 影子对比观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef ENABLE_SENSORLESS
#define ENABLE_SENSORLESS 0 /*!< 真无感闭环启动开关 */
#endif

#elif FOC_PROFILE == FOC_PROFILE_FULL

#ifndef ENABLE_CURRENT_DECOUPLE
#define ENABLE_CURRENT_DECOUPLE 1 /*!< 电流环 dq 前馈解耦开关 */
#endif
#ifndef ENABLE_BEMF_FF
#define ENABLE_BEMF_FF 1 /*!< 反电势前馈开关 */
#endif
#ifndef ENABLE_SPEED_LADRC
#define ENABLE_SPEED_LADRC 1 /*!< 速度环一阶 LADRC 开关 */
#endif
#ifndef ENABLE_DEADTIME_COMP
#define ENABLE_DEADTIME_COMP 1 /*!< 逆变器死区补偿开关 */
#endif
#ifndef OBS_ACTIVE_TYPE
#define OBS_ACTIVE_TYPE OBS_TYPE_FLUX /*!< 主观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef OBS_SHADOW_TYPE
#define OBS_SHADOW_TYPE OBS_TYPE_NONE /*!< 影子对比观测器算法类型（NONE/FLUX/SMO） */
#endif
#ifndef ENABLE_SENSORLESS
#define ENABLE_SENSORLESS 1 /*!< 真无感闭环启动开关 */
#endif

#else
#error "Unsupported FOC_PROFILE value! Use 1 (BEGINNER), 2 (SENSORED), or 3 (FULL)."
#endif

/* 2. 板卡精细标定微调（换新板卡可先置 1.0f） ----------------------------------*/
#ifndef ADC_IC_GAIN_CORR
#define ADC_IC_GAIN_CORR (1.014206f) /*!< C 相相对 A 相通道增益校正系数（B 相悬空实测标定） */
#endif

/* 3. 速度环一阶 LADRC 参数 ----------------------------------------------------*/
#define LADRC_SPEED_WC 180.0f /*!< 速度环控制器带宽 ωc (rad/s) */
#define LADRC_SPEED_WO 240.0f /*!< 速度环扩张状态观测器带宽 ωo (rad/s) */
#define LADRC_SPEED_B0 13000.0f /*!< 速度环控制增益 b0 ((rpm/s)/A)，对应 ≈1.2*Kt/J */

/* 4. 逆变器两段折线死区补偿参数 -----------------------------------------------*/
#define DEADTIME_COMP_NS 640.0f /*!< 等效死区补偿时间 (ns) */
#define DEADTIME_I1_A 0.050f /*!< 两段折线第一拐点电流 (A) */
#define DEADTIME_K1 0.90f /*!< 第一拐点归一化幅值 (0~1) */
#define DEADTIME_I2_A 0.30f /*!< 上饱和电流阈值 (A) */
#define DEADTIME_OL_LPF_HZ 2.0f /*!< 开环旋转坐标系 dq 电流低通截止频率 (Hz，建议 1.5~2.0) */

/* 5. 无感观测器参数 ----------------------------------------------------------*/
#define OBS_OMEGA_E_LIMIT 600.0f /*!< 观测器 PLL 积分电角速度统一钳位 (rad/s) */

#define OBS_FLUX_K_RATIO 1.2f /*!< 磁链观测器速度自适应系数：k_obs = clamp(ratio*|ωe|, min, max) */
#define OBS_FLUX_K_MIN 25.0f /*!< 磁链观测器低速最小收敛增益 (rad/s) */
#define OBS_FLUX_K_MAX 350.0f /*!< 磁链观测器高速最大收敛增益 (rad/s) */
#define OBS_FLUX_PLL_BW_HZ 50.0f /*!< 磁链 PLL 自然频率参数 (Hz) */

#define OBS_SMO_K_SLIDE_V 1.5f /*!< SMO 饱和滑模电压幅值 (V)，需大于最大反电势 */
#define OBS_SMO_I_BAND_A 0.9f /*!< SMO 边界层宽度 (A) */
#define OBS_SMO_LPF_MIN_HZ 18.0f /*!< SMO 反电势自适应低通下限 (Hz) */
#define OBS_SMO_LPF_MAX_HZ 120.0f /*!< SMO 反电势自适应低通上限 (Hz) */
#define OBS_SMO_LPF_RATIO 2.2f /*!< SMO 自适应低通倍率：omega_lpf = clamp(2.2*|ωe|, min, max) */
#define OBS_SMO_PLL_BW_HZ 15.0f /*!< SMO 归一化 PLL 带宽 (Hz) */
#define OBS_SMO_E_MIN_V 0.025f /*!< SMO 反电势锁相门槛 (V，约 13 rpm) */
#define OBS_SMO_DIR_HYST 2.0e-7f /*!< SMO 叉积自动判向迟滞阈值 (V^2) */

/* 6. 真无感启动与闭环控制参数 -------------------------------------------------*/
#define SL_IF_CURRENT_A 1.0f /*!< 对齐与 I/F 强拖 d 轴电流 (A) */
#define SL_PRE_KICK_RAMP_TICKS 1200U /*!< 90° 预牵引电流软起时长：60ms */
#define SL_PRE_KICK_TICKS 1600U /*!< 90° 预牵引总时长：80ms */
#define SL_ALIGN_TICKS 4400U /*!< 0° 对齐保持时长：220ms */
#define SL_IF_ACCEL_RPM_S 400.0f /*!< I/F 强拖加速度 (rpm/s) */
#define SL_HANDOFF_RPM 75.0f /*!< 切入无感闭环的基准目标拖动转速 (rpm) */
#define SL_IF_MIN_TICKS 5600U /*!< I/F 最短运行时长：280ms */
#define SL_LOCK_CONFIRM_TICKS 120U /*!< 锁相条件连续保持确认时长：6ms */
#define SL_ID_DECAY_TICKS 600U /*!< 切闭环后 id 斜坡过渡速率对应时长：30ms */
#define SL_MIN_SPEED_RPM 50.0f /*!< 无感闭环最低维持转速 (rpm) */
#define SL_SPEED_KP 0.0035f /*!< 无感速度环 PI 比例增益 (A/rpm) */
#define SL_SPEED_KI 0.05f /*!< 无感速度环 PI 积分增益 (A/(rpm·s)) */
#define SL_CLOSED_ID_BIAS_A 0.30f /*!< 无感闭环低速 d 轴偏置 (A) */
#define SL_CLOSED_ID_FADE_START_RPM 220.0f /*!< d 轴偏置淡出起始转速 (rpm) */
#define SL_CLOSED_ID_FADE_END_RPM 280.0f /*!< d 轴偏置淡出结束转速 (rpm)，此后 id=0 */
#define SL_IF_TIMEOUT_TICKS 30000U /*!< I/F 启动未锁相超时保护：1.5s */
#define SL_STALL_MIN_RPM 20.0f /*!< 闭环失步转速下限 (rpm) */
#define SL_STALL_CONFIRM_TICKS 3000U /*!< 闭环失步连续确认时长：150ms */

/* 7. 自动校准与辨识插件（默认关闭，按需开启） ----------------------------------*/
#ifndef ENABLE_CALIB_ZERO
#define ENABLE_CALIB_ZERO 0 /*!< 1: 启用一键零位与方向校准插件 */
#endif
#define CALIB_CURRENT_A 1.50f /*!< 校准吸合目标电流 (A) */
#define CALIB_MAX_VOLT_V 2.00f /*!< 校准安全电压上限 (V) */

#ifndef ENABLE_IDENTIFY_RL
#define ENABLE_IDENTIFY_RL 0 /*!< 1: 启用 Rs / Ld / Lq 自动辨识 */
#endif
#define IDENT_RL_CURRENT_LIMIT_A 6.0f /*!< 辨识软件限流 (A) */
#define IDENT_RS_I1_A 0.8f /*!< Rs 第一档测试电流 (A) */
#define IDENT_RS_I2_A 2.0f /*!< Rs 第二档测试电流 (A) */
#define IDENT_RS_SLEW_V_S 2.0f /*!< Rs 寻流升压斜率 (V/s) */
#define IDENT_RS_MAX_V 3.0f /*!< Rs 测试电压上限 (V) */
#define IDENT_LS_V 1.2f /*!< Ld/Lq 1kHz 无偏置方波幅值 (V) */
#define IDENT_LS_MAX_MOVE_RAD 0.045f /*!< 注入期间允许的最大转子微动 (rad) */

#ifndef ENABLE_IDENTIFY_FLUX
#define ENABLE_IDENTIFY_FLUX 0 /*!< 1: 启用永磁磁链自动辨识（双速差分法） */
#endif
#define IDENT_FLUX_RPM_LOW 170.0f /*!< 低速测量点转速 (rpm) */
#define IDENT_FLUX_RPM_HIGH 310.0f /*!< 高速测量点转速 (rpm) */
#define IDENT_FLUX_SPEED_LIMIT_RPM 360.0f /*!< 辨识过程转速上限 (rpm) */
#define IDENT_FLUX_ID_BIAS_A 1.0f /*!< d 轴偏置电流 (A) */
#define IDENT_FLUX_MIN_WB 0.0002f /*!< 磁链结果合理下限 (Wb) */
#define IDENT_FLUX_MAX_WB 0.5000f /*!< 磁链结果合理上限 (Wb) */
#define IDENT_FLUX_STOP_RPM 10.0f /*!< 启动前近静止判定阈值 (rpm) */

/* 8. 台架专属补偿槽位（按需填参开启，默认 0 零开销） ---------------------------*/
#ifndef ENABLE_ENC_LINEARIZE
#define ENABLE_ENC_LINEARIZE 0 /*!< 槽位 1: 编码器 1+2 阶谐波线性化 */
#endif
#define COMP_ENC_H1_AMP_DEG 0.406f /*!< 编码器 1 阶谐波幅值 (°) */
#define COMP_ENC_H1_PHASE_DEG (-34.7f) /*!< 编码器 1 阶谐波相位 (°) */
#define COMP_ENC_H2_AMP_DEG 0.881f /*!< 编码器 2 阶谐波幅值 (°) */
#define COMP_ENC_H2_PHASE_DEG (-163.3f) /*!< 编码器 2 阶谐波相位 (°) */

#ifndef ENABLE_SPEED_HARM_COMP
#define ENABLE_SPEED_HARM_COMP 0 /*!< 槽位 2: 测速高阶谐波修正 */
#endif
#define COMP_SPD_HARM_ORDER 36.0f /*!< 测速谐波阶次 */
#define COMP_SPD_HARM_AMP_RAD 0.004075f /*!< 测速谐波幅值 (rad) */
#define COMP_SPD_HARM_PHASE_RAD (-0.160570f) /*!< 测速谐波相位 (rad) */
#define COMP_SPD_HARM_OFFSET_S (-0.000335f) /*!< 测速谐波时间偏移 (s) */
#define COMP_SPD_FADE_START_RPM 15.0f /*!< 谐波修正淡出起始转速 (rpm) */
#define COMP_SPD_FADE_END_RPM 35.0f /*!< 谐波修正淡出结束转速 (rpm) */

#ifndef ENABLE_COGGING_COMP
#define ENABLE_COGGING_COMP 0 /*!< 槽位 3: 摩擦 + 齿槽前馈总开关 */
#endif
#define COMP_FRICTION_A 0.122f /*!< 摩擦前馈电流 (A) */
#ifndef ENABLE_COGGING_LUT
#define ENABLE_COGGING_LUT 0 /*!< 1: 启用 Addons/Comp/cogging_table.h 查表 */
#endif
#define COMP_COGGING_LUT_SIZE 1024U /*!< 齿槽前馈查表点数 */
#define COMP_COGGING_LEAD_S 0.001f /*!< 齿槽前馈超前时间 (s) */

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_CONFIG_ADV_H */