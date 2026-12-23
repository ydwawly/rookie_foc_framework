/**
  * @file calib.h
  * @brief 静态参数一键辨识（电零位/方向 -> 双档 Rs -> 1 kHz 方波 Ld/Lq）
  */

#ifndef CALIB_H
#define CALIB_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "motor.h"
#include <stdbool.h>
#include <stdint.h>

/* 可调参数（激励电流按 MOTOR_MAX_CURRENT_A 自动缩放） */
#define CALIB_CURR_LIMIT_A ((2.0f * MOTOR_MAX_CURRENT_A < PROTECT_CURRENT_MAX_A) \
                            ? (2.0f * MOTOR_MAX_CURRENT_A) : PROTECT_CURRENT_MAX_A) /*!< 过流保护 (A) */
#define CALIB_REST_TICKS 4000U /*!< 实验间 0 V 休止：200 ms */
#define CALIB_MAX_MOVE_RAD 0.045f /*!< 静态注入允许微动上限 (rad) */

#define ZERO_CURR_A (0.60f * MOTOR_MAX_CURRENT_A) /*!< 对齐 d 轴电流 (A) */
#define ZERO_MAX_VOLT_V 2.50f /*!< 对齐电压上限 (V) */
#define ZERO_CYC_TICKS 6000U /*!< 单电周期扫角：300 ms */
#define ZERO_SWEEP_TICKS ((1U + MOTOR_POLE_PAIRS) * ZERO_CYC_TICKS) /*!< 1 热身 + 1 整机械圈 */

#define RS_I1_A (0.25f * MOTOR_MAX_CURRENT_A) /*!< Rs 低档电流 (A) */
#define RS_I2_A (0.65f * MOTOR_MAX_CURRENT_A) /*!< Rs 高档电流 (A) */
#define RS_MAX_VOLT_V 3.0f /*!< Rs 寻流电压上限 (V) */

#define LS_VOLT_V 1.20f /*!< 1 kHz 方波幅值 (V) */
#define LS_PERIOD 20U /*!< 20 kHz / 1 kHz = 20 点/周期 */
#define LS_WARM_TICKS (LS_PERIOD * 10U) /*!< 热身：10 ms */
#define LS_FIT_TICKS (LS_PERIOD * 60U) /*!< 基波统计：60 ms */

/* 枚举定义 */
typedef enum
{
    CALIB_STATUS_IDLE = 0U, /*!< 空闲 */
    CALIB_STATUS_RUNNING = 1U, /*!< 辨识中 */
    CALIB_STATUS_OK = 2U, /*!< 完成，结果已回写 Motor_t */
    CALIB_STATUS_ERR = 3U /*!< 异常中止，阶段见 fail_phase */
} CalibStatus_t;

typedef enum
{
    CALIB_STAGE_IDLE = 0U,
    CALIB_STAGE_ZERO = 1U, /*!< 双向电零位与方向 */
    CALIB_STAGE_RS = 2U, /*!< 双档差分相电阻 Rs */
    CALIB_STAGE_LD = 3U, /*!< d 轴电感 Ld */
    CALIB_STAGE_LQ = 4U, /*!< q 轴电感 Lq */
    CALIB_STAGE_APPLY_PI = 5U /*!< PWM 已关闭，等待主循环写回参数并更新 PI */
} CalibStage_t;

typedef enum
{
    CALIB_TICK_RUN = 0U,
    CALIB_TICK_DONE,
    CALIB_TICK_FAIL
} CalibTick_t;

typedef enum
{
    ZERO_PREPULL = 0U, /*!< 90° 预牵引 200 ms，破 180° 死点 */
    ZERO_ALIGN = 1U, /*!< 0° 对齐 400 ms，记起点角 */
    ZERO_FWD = 2U, /*!< 正扫整圈并判方向 */
    ZERO_PAUSE = 3U, /*!< 换向停顿 200 ms */
    ZERO_BWD = 4U, /*!< 反扫整圈并圆周取中 */
    ZERO_HOLD = 5U /*!< 0° 保持 300 ms，交接 Rs */
} ZeroStep_t;

typedef enum
{
    RS_RAMP = 0U, /*!< 斜坡寻流 */
    RS_WAIT = 1U, /*!< 稳态等待 100 ms */
    RS_AVG = 2U /*!< 512 点均值采样 */
} RsStep_t;

/* 结构体定义 */
typedef struct
{
    volatile CalibStatus_t status; /*!< 辨识状态 */
    volatile uint8_t fail_phase; /*!< 失败阶段：1=零位 2=Rs 3=Ld 4=Lq */
    int8_t encoder_sign; /*!< 编码器方向 (+1 / -1) */
    float elec_zero; /*!< 电角度零位 (rad) */
    float rs; /*!< 相电阻 Rs (Ohm) */
    float ld; /*!< d 轴电感 Ld (H) */
    float lq; /*!< q 轴电感 Lq (H) */
} CalibResult_t;

typedef struct
{
    uint8_t step;
    int8_t sign;
    uint32_t tick;
    float start_raw;
    float v_out;
    float fwd_cos;
    float fwd_sin;
    float bwd_cos;
    float bwd_sin;
} CalibZero_t;

typedef struct
{
    uint8_t step;
    uint8_t level; /*!< 0=低档 I1，1=高档 I2 */
    uint32_t tick;
    float start_mech;
    float v_cmd;
    float sum_i;
    float sum_v;
    float i1;
    float v1;
} CalibRs_t;

typedef struct
{
    bool is_d; /*!< true=Ld，false=Lq */
    uint32_t tick;
    float start_mech;
    float lock_s;
    float lock_c;
    float u_re; /*!< 电压基波 DFT 实部 */
    float u_im; /*!< 电压基波 DFT 虚部 */
    float i_re; /*!< 电流基波 DFT 实部 */
    float i_im; /*!< 电流基波 DFT 虚部 */
} CalibLs_t;

/* 对外接口 */
extern CalibResult_t calib_res; /*!< 全局辨识结果 */

/* 必须先确认并设置 MOTOR_POLE_PAIRS，极对数未知时禁止辨识。 */
bool Calib_StartStatic(Motor_t *m);
void Calib_Abort(void);
bool Calib_IsRunning(void);
void Calib_FastTick_20kHz(Motor_t *m);
void Calib_Process(Motor_t *m);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* CALIB_H */
