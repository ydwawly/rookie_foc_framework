/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机控制核心模块对外接口（新手必读）。
  *          双节拍经典 FOC 架构：
  *           + 20kHz 快环：采样 → 过流保护 → Clarke/Park → 电流 PI → 反Park → SVPWM
  *           + 1kHz  慢环：测速 → 慢速保护 → 位置环 → 速度环
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor_config.h"
#include "foc_math.h"
#include "pid.h"
#include "protect.h"
#if ENABLE_SPEED_LADRC
#include "ladrc.h"
#endif
#include <stdbool.h>
#include <stdint.h>

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 电机运行状态
  */
typedef enum
{
    MOTOR_STATE_IDLE = 0, /*!< 停机待命：PWM 关断 */
    MOTOR_STATE_CALIB, /*!< 校准/辨识中 */
    MOTOR_STATE_RUN, /*!< 正常运行 */
    MOTOR_STATE_FAULT /*!< 故障锁存：需手动清故障 */
} MotorState_t;

/**
  * @brief 控制模式
  */
typedef enum
{
    CTRL_MODE_OPENLOOP = 0, /*!< 0: 开环电压强拖（无需编码器） */
    CTRL_MODE_TORQUE, /*!< 1: 电流/力矩闭环 */
    CTRL_MODE_SPEED, /*!< 2: 速度闭环 */
    CTRL_MODE_POSITION, /*!< 3: 位置闭环 */
    CTRL_MODE_SENSORLESS /*!< 4: 真无感速度闭环 */
} CtrlMode_t;

/**
  * @brief 校准任务类型
  */
typedef enum
{
    CALIB_NONE = 0,
    CALIB_ZERO, /*!< 零位与方向校准 */
    CALIB_RL, /*!< Rs / Ld / Lq 辨识 */
    CALIB_FLUX, /*!< 永磁磁链辨识 */
    CALIB_ALL /*!< 一键全套：ZERO → RL → FLUX */
} CalibTask_t;

/**
  * @brief 校准执行状态
  */
typedef enum
{
    CALIB_IDLE = 0,
    CALIB_RUNNING,
    CALIB_OK,
    CALIB_ERR
} CalibStatus_t;

/**
  * @brief 电机总控结构体（常用观测字段置顶，方便 Live Watch 快速查看）
  */
typedef struct Motor_s
{
    /* ---- 1. 最常用运行状态与实时监控（Live Watch 置顶） ---- */
    volatile MotorState_t state; /*!< 当前状态 */
    volatile CtrlMode_t mode; /*!< 当前控制模式 */
    volatile uint16_t fault_code; /*!< 故障位掩码 */
    float target_vel; /*!< 目标转速 (rpm) */
    float speed_rpm; /*!< 实测机械转速 (rpm) */
    float target_iq; /*!< q 轴电流目标 (A) */
    float iq; /*!< q 轴电流反馈 (A) */
    float target_id; /*!< d 轴电流目标 (A) */
    float id; /*!< d 轴电流反馈 (A) */
    float target_pos; /*!< 目标位置 (rad) */
    float total_pos; /*!< 累计总位置 (rad) */
    float vbus; /*!< 母线电压 (V) */

    /* ---- 2. 开环调试与电机本体参数 ---- */
    float openloop_rpm; /*!< 开环拖动转速 (rpm) */
    float openloop_uq; /*!< 开环施加电压 (V) */
    int8_t encoder_sign; /*!< 编码器方向 (+1 / -1) */
    float elec_zero; /*!< 电角度零位 (rad) */
    float rs, ld, lq; /*!< 相电阻(Ω)、d/q 轴电感(H) */
    float flux_linkage; /*!< 永磁体磁链 (Wb) */

    /* ---- 3. 传感器原始量与 FOC 中间变量 ---- */
    float ia, ib, ic; /*!< 三相相电流 (A) */
    float mech_angle; /*!< 单圈机械角 [0, 2π) (rad) */
    float elec_angle; /*!< 当前电角度 [0, 2π) (rad) */
    float vel_ref; /*!< 斜坡平滑后的转速参考 (rpm) */
    float ud, uq; /*!< d/q 轴电压指令 (V) */
    float u_alpha, u_beta; /*!< α/β 轴总电压指令 (V) */
    float duty_a, duty_b, duty_c; /*!< 三相 PWM 占空比 (0~1) */
    FOC_Modulation_t modulation; /*!< SVPWM 母线电压预计算缓存 */

    /* ---- 4. 三环控制器与测速历史 ---- */
    PID_t pid_id; /*!< d 轴电流环 PI */
    PID_t pid_iq; /*!< q 轴电流环 PI */
    PID_t pid_speed; /*!< 速度环 PI */
#if ENABLE_SPEED_LADRC
    LADRC_t ladrc_speed; /*!< 速度环一阶 LADRC（仅开启时编译） */
#endif
    PID_t pid_pos; /*!< 位置环 P */
    float prev_mech_angle; /*!< 上一帧机械角（差分测速用） */
    bool pos_inited; /*!< 测速历史初始化标志 */
} Motor_t;

/* Exported functions --------------------------------------------------------*/
void Motor_Init(Motor_t *m);
void Motor_UpdateCurrentPI(Motor_t *m);
void Motor_ResetControllers(Motor_t *m);
bool Motor_Enable(Motor_t *m, CtrlMode_t mode);
void Motor_Disable(Motor_t *m);
void Motor_EmergencyStop(Motor_t *m);
bool Motor_ClearFault(Motor_t *m);
bool Motor_StartCalib(Motor_t *m, CalibTask_t task);
void Motor_ProcessCalibration(Motor_t *m);
void Motor_FastLoop_20kHz(Motor_t *m);
void Motor_SlowLoop_1kHz(Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_H */