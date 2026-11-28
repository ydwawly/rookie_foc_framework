//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_H

#include "pid.h"
#include "protect.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    MOTOR_STATE_IDLE = 0,   // 停机待命（PWM 关断）
    MOTOR_STATE_CALIB,      // 校准模式（阶段二接入）
    MOTOR_STATE_RUN,        // 正常运行
    MOTOR_STATE_FAULT       // 故障保护锁存（PWM 关断）
} MotorState_t;

typedef enum {
    CTRL_MODE_OPENLOOP = 0, // 开环电压强拖（验证硬件与转向）
    CTRL_MODE_TORQUE,       // 电流/力矩闭环 (Id=0, Iq=target_iq)
    CTRL_MODE_SPEED,        // 速度闭环（第 3 步接入）
    CTRL_MODE_POSITION      // 位置闭环（第 3 步接入）
} CtrlMode_t;

typedef struct Motor_s {
    /* ---- 1. 状态与目标指令 ---- */
    volatile MotorState_t state;
    volatile CtrlMode_t   mode;
    volatile uint16_t     fault_code;
    int8_t  encoder_sign;   // 编码器方向 (+1/-1)，上电取默认宏，校准后自动更新
    float   elec_zero;      // 电角度零位 (rad)，上电取默认宏，校准后自动更新

    float openloop_rpm;     // 开环目标机械转速 (rpm)
    float openloop_uq;      // 开环目标 q 轴电压 (V)
    float target_iq;        // 电流环目标 Iq (A)
    float target_vel;       // 速度环目标转速 (rpm，第 3 步使用)
    float target_pos;       // 位置环目标位置 (rad，第 3 步使用)

    /* ---- 2. 传感器实时反馈（只读观察区） ---- */
    float ia, ib, ic;       // 三相实测电流 (A)
    float vbus;             // 母线电压 (V)
    float mech_angle;       // 编码器单圈机械角 [0, 2π) (rad)
    float elec_angle;       // 当前使用的电角度 [0, 2π) (rad)
    float speed_rpm;        // 实测机械转速 (rpm，第 3 步使用)
    float total_pos;        // 多圈连续位置 (rad，第 3 步使用)

    /* ---- 3. FOC 中间过程量（调试器/VOFA 一览无余） ---- */
    float vel_ref;          // 经过斜坡限幅后的当前速度给定 (rpm)
    float id, iq;           // 实测 dq 电流 (A)
    float ud, uq;           // 控制器输出 dq 电压 (V)
    float u_alpha, u_beta;  // 反 Park 后的 αβ 电压 (V)
    float duty_a, duty_b, duty_c;

    /* ---- 4. 三环通用 PI 实例 ---- */
    PID_t pid_id;
    PID_t pid_iq;
    PID_t pid_speed;
    PID_t pid_pos;
    float prev_mech_angle;  // 上一 1ms 周期的机械角，用于解绕测速
    bool  pos_inited;       // 首帧基准标志
} Motor_t;

/** @brief 初始化电机结构体，按 Rs/Ld/Lq 和目标带宽自动整定电流环 PI。 */
void Motor_Init(Motor_t *m);
/** @brief 安全启动指定模式（母线不在正常范围或有未清故障时拒绝启动）。 */
bool Motor_Enable(Motor_t *m, CtrlMode_t mode);
/** @brief 正常停机：立即关断门极驱动并复位控制器。 */
void Motor_Disable(Motor_t *m);
/** @brief 紧急停机并进入 FAULT 态（由保护模块触发）。 */
void Motor_EmergencyStop(Motor_t *m);
/** @brief 确认安全后清除故障，回到 IDLE（不自动重启）。 */
bool Motor_ClearFault(Motor_t *m);
/** @brief 20kHz ADC 注入中断入口：完成整条 FOC 电流闭环。 */
void Motor_FastLoop_20kHz(Motor_t *m);
/** @brief 1kHz TIM2 中断入口：更新母线、慢环保护（第 3 步加入速度/位置环）。 */
void Motor_SlowLoop_1kHz(Motor_t *m);
bool Motor_StartCalib(Motor_t *m);
#endif //ROOKIE_FOC_FRAMEWORK_MOTOR_H