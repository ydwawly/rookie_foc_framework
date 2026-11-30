/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机控制核心模块对外接口。
  *          定义电机状态机、控制模式、校准任务与 Motor_t 总控结构体，
  *          提供双节拍控制入口：
  *           + 20kHz 快环：采样 → 保护 → 校准/电流闭环 → 死区补偿 → SVPWM
  *           + 1kHz 慢环：测速 → 保护 → 位置环 → 速度环 → 前馈叠加
  *           + 状态管理：使能/停机/急停/清故障（关中断原子切换）
  *           + 校准任务：零位 / RL / 磁链 / 一键全套
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include "protect.h"
#include <stdbool.h>
#include <stdint.h>
#include "foc_math.h"

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 电机运行状态
  */
typedef enum
{
    MOTOR_STATE_IDLE = 0, /*!< 停机待命状态：PWM 关断，无输出 */
    MOTOR_STATE_CALIB, /*!< 校准/辨识模式：执行参数校准与辨识任务 */
    MOTOR_STATE_RUN, /*!< 正常运行状态：执行闭环控制 */
    MOTOR_STATE_FAULT /*!< 故障保护锁存状态：触发保护后锁存，PWM 关断，需手动清故障 */
} MotorState_t;

/**
  * @brief 控制模式
  */
typedef enum
{
    CTRL_MODE_OPENLOOP = 0, /*!< 开环电压强拖：开环施加电压拖动转子，无需编码器 */
    CTRL_MODE_TORQUE, /*!< 电流/转矩闭环：d/q 轴电流指令直接给定，Id=0 控制 */
    CTRL_MODE_SPEED, /*!< 速度闭环：外环速度 PI，内环电流 PI */
    CTRL_MODE_POSITION /*!< 位置闭环：外环位置 PI，中环速度 PI，内环电流 PI */
} CtrlMode_t;

/**
  * @brief 校准任务类型
  */
typedef enum
{
    CALIB_NONE = 0, /*!< 无校准任务 */
    CALIB_ZERO, /*!< 零位校准：电零位、编码器方向与极对数辨识 */
    CALIB_RL, /*!< 静态 RL 辨识：静止状态下测量相电阻 Rs、d/q 轴电感 Ld/Lq */
    CALIB_FLUX, /*!< 旋转磁链辨识：双速差分法测量永磁磁链 ψf */
    CALIB_ALL /*!< 一键全套校准：串行执行 ZERO → RL → FLUX 全流程 */
} CalibTask_t;

/**
  * @brief 校准执行状态
  */
typedef enum
{
    CALIB_IDLE = 0, /*!< 校准空闲 */
    CALIB_RUNNING, /*!< 校准运行中 */
    CALIB_OK, /*!< 校准成功 */
    CALIB_ERR /*!< 校准失败 */
} CalibStatus_t;

/**
  * @brief 电机总控结构体：状态、参数、反馈、中间量与控制器集中管理，
  *        调试器/VOFA 可一览无余。
  */
typedef struct Motor_s
{
    /* ---- 1. 运行状态与电机本体参数 ---- */
    volatile MotorState_t state; /*!< 电机运行状态（volatile 保证中断与主循环可见） */
    volatile CtrlMode_t mode; /*!< 当前控制模式 */
    volatile uint16_t fault_code; /*!< 故障码，记录触发保护的具体原因 */
    int8_t encoder_sign; /*!< 编码器方向系数：+1 或 -1 */
    float elec_zero; /*!< 电零位偏移 (rad)，机械角转电角度的基准偏移 */
    float rs, ld, lq; /*!< 电机本体参数：相电阻(Ω)、d 轴电感(H)、q 轴电感(H) */
    float flux_linkage; /*!< 永磁体磁链幅值 (Wb) */

    float openloop_rpm; /*!< 开环模式目标转速 (rpm) */
    float openloop_uq; /*!< 开环模式 q 轴电压幅值 (V) */
    float target_id; /*!< d 轴电流目标值 (A) */
    float target_iq; /*!< q 轴电流目标值 (A) */
    float target_vel; /*!< 目标转速 (rpm) */
    float target_pos; /*!< 目标位置 (rad) */

    /* ---- 2. 传感器实时反馈数据 ---- */
    float ia, ib, ic; /*!< 三相电流采样值 (A) */
    float vbus; /*!< 母线电压采样值 (V) */
    FOC_Modulation_t modulation; /*!< SVPWM 调制预计算参数，随母线电压在慢环刷新 */
    float mech_angle; /*!< 机械角度 (rad)，编码器原始值经线性化修正后 */
    float elec_angle; /*!< 电角度 (rad)，机械角换算得到 */
    float speed_rpm; /*!< 机械转速 (rpm) */
    float total_pos; /*!< 累计总位置 (rad)，无环绕累计，用于长时角速度计算 */

    /* ---- 3. FOC 运算中间变量 ---- */
    float vel_ref; /*!< 速度环输出的转速指令 (rpm)，带斜坡平滑 */
    float id, iq; /*!< d/q 轴电流反馈值 (A)，Park 变换输出 */
    float ud, uq; /*!< d/q 轴电压指令 (V)，电流环 PI 输出 */
    float u_alpha, u_beta; /*!< α/β 轴电压指令 (V)，反 Park 变换输出 */
    float u_eff_alpha, u_eff_beta; /*!< α/β 轴定子有效施加电压（去死区、含饱和） (V) */
    float duty_a, duty_b, duty_c; /*!< 三相 PWM 占空比（0~1），SVPWM 输出 */

    /* ---- 4. 三环 PID 控制器与测速历史 ---- */
    PID_t pid_id; /*!< d 轴电流环 PID 控制器 */
    PID_t pid_iq; /*!< q 轴电流环 PID 控制器 */
    PID_t pid_speed; /*!< 速度环 PID 控制器 */
    PID_t pid_pos; /*!< 位置环 PID 控制器 */
    float prev_mech_angle; /*!< 上一帧机械角度，用于差分测速 */
    bool pos_inited; /*!< 位置初始化标志：首次采样后置位，避免测速跳变 */
} Motor_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup MOTOR_Exported_Functions 电机控制对外接口
  * @brief    函数详细说明见 motor.c 定义处
  * @{
  */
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
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_H */