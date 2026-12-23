/**
  * @file motor.h
  * @brief 经典三环 FOC 核心（20 kHz 电流环 + 20 分频 1 kHz 速度/位置环）
  */

#ifndef MOTOR_H
#define MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pid.h"
#include "protect.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MOTOR_STATE_IDLE = 0x00U, /*!< 待命：功率级关断 */
    MOTOR_STATE_RUN = 0x01U, /*!< 运行中：FOC 控制环接管功率级 */
    MOTOR_STATE_FAULT = 0x02U, /*!< 故障锁存：功率级关断，需清故障恢复 */
    MOTOR_STATE_CALIB = 0x03U /*!< 参数辨识中：外部辨识模块接管功率级 */
} MotorState_t;

typedef enum
{
    CTRL_MODE_OPENLOOP = 0x00U, /*!< 开环电压强拖（不依赖编码器） */
    CTRL_MODE_TORQUE = 0x01U, /*!< 力矩/电流闭环 */
    CTRL_MODE_SPEED = 0x02U, /*!< 速度闭环 */
    CTRL_MODE_POSITION = 0x03U /*!< 位置闭环 */
} CtrlMode_t;

typedef struct
{
    /* [1] 系统状态（只读，由状态机维护） */
    volatile MotorState_t state; /*!< 当前状态与功率级唯一归属 */
    volatile CtrlMode_t mode; /*!< 当前生效的控制模式 */
    volatile uint16_t fault_code; /*!< 故障位组合（FaultFlags_t 按位或） */

    /* [2] 用户目标（仅在对应模式下生效） */
    float openloop_rpm; /*!< 开环旋转指令 (rpm) */
    float openloop_uq; /*!< 开环 q 轴电压指令 (V) */
    float target_id; /*!< 闭环 d 轴电流给定 (A)，常规为 0 */
    float target_iq; /*!< 力矩模式 q 轴电流给定 (A) */
    float target_speed; /*!< 速度模式目标转速 (rpm) */
    float target_pos; /*!< 位置模式目标累计位置 (rad) */

    /* [3] 算法参考与输出（供调试与补偿层读写） */
    float speed_ref; /*!< 速度环参考转速 (rpm)，斜坡平滑后 */
    float id_ref; /*!< 电流环实际 d 轴电流参考 (A) */
    float iq_ref; /*!< 电流环实际 q 轴电流参考 (A) */
    float ud; /*!< d 轴电压指令 (V) */
    float uq; /*!< q 轴电压指令 (V) */
    float duty_a; /*!< A 相 PWM 占空比 [0, 1] */
    float duty_b; /*!< B 相 PWM 占空比 [0, 1] */
    float duty_c; /*!< C 相 PWM 占空比 [0, 1] */

    /* [4] 传感器物理反馈 */
    float speed_rpm; /*!< 实测转速 (rpm) */
    float total_pos; /*!< 累计机械位置 (rad) */
    float id; /*!< d 轴电流反馈 (A) */
    float iq; /*!< q 轴电流反馈 (A) */
    float ia; /*!< A 相电流 (A) */
    float ib; /*!< B 相电流 (A) */
    float ic; /*!< C 相电流 (A) */
    float mech_angle; /*!< 单圈机械角 [0, 2π) (rad) */
    float elec_angle; /*!< 当前换相电角度 [0, 2π) (rad) */
    float vbus; /*!< 母线电压 (V) */
    float temp_c; /*!< MOS 温度 (℃) */

    /* [5] 电机本体参数（初始化载入，辨识后自动更新） */
    int8_t encoder_sign; /*!< 编码器方向符号 (+1 或 -1) */
    float elec_zero; /*!< 电角度零位偏移 (rad) */
    float rs; /*!< 相电阻 Rs (Ω) */
    float ld; /*!< d 轴电感 Ld (H) */
    float lq; /*!< q 轴电感 Lq (H) */
    float flux_linkage; /*!< 永磁体磁链 ψf (Wb) */

    /* [6] 三环控制器与节拍内部状态 */
    PID_t pid_id; /*!< d 轴电流环 PI */
    PID_t pid_iq; /*!< q 轴电流环 PI */
    PID_t pid_speed; /*!< 速度环 PI */
    PID_t pid_pos; /*!< 位置环 P */
    float prev_mech_angle; /*!< 上拍机械角 (rad) */
    uint8_t slow_div; /*!< 20 kHz -> 1 kHz 慢环分频计数 */
    bool pos_inited; /*!< 机械角历史初始化标志 */
} Motor_t;

void Motor_Init(Motor_t *m);
bool Motor_Enable(Motor_t *m, CtrlMode_t mode);
void Motor_Disable(Motor_t *m);
void Motor_Fault(Motor_t *m, uint16_t fault_bits);
bool Motor_ClearFault(Motor_t *m);
void Motor_FastLoop_20kHz(Motor_t *m);
void Motor_UpdateCurrentPI(Motor_t *m);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_H */
