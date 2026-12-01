/**
  ******************************************************************************
  * @file    identify_rl.c
  * @brief   电机 Rs / Ld / Lq 参数自动辨识实现。
  *          状态机流程：[若 |θe| > 10° 则自动 0° 电角轻对齐并休止判稳]
  *          → Rs 两档（首拍锁角→升压寻流→稳态等待→均值采样）→ 两点法解算
  *          → Ld 滤波判稳休止→方波注入→DFT 解算 → Lq 滤波判稳休止→方波注入→DFT 解算。
  * @note    中断侧只做注入与累加，参数解算全部在主循环 Process 中执行；
  *          2 拍电压延迟管线对齐 PWM 双缓冲与采样延迟，保证 U/I 严格对应。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "identify_rl.h"
#include "motor_config.h"
#include "foc_math.h"
#include <math.h>
#include "foc_port.h"

#if ENABLE_IDENTIFY_RL

/* Private define ------------------------------------------------------------*/
#define RL_REST_LPF_ALPHA 0.01f /*!< 休止判稳 5ms 一阶低通系数（20kHz: 50us / 5ms） */
#define RL_REST_CURRENT_MAX_A 0.08f /*!< 休止判稳滤波残余电流模长上限 (A) */
#define RL_REST_ANGLE_PP_RAD 0.001f /*!< 休止判稳滤波机械角峰峰值上限 (rad) */
#define RL_REST_QUIET_TICKS 200U /*!< 休止判稳连续静止时长：10ms */
#define RL_LS_MAX_R_AC_OHM 5.0f /*!< 电感基波等效交流电阻合理上限 (Ω) */

#define RL_ALIGN_SKIP_RAD 0.175f /*!< 起始电角小于约 10° 时跳过预对齐（一键紧接零位时免动作） */
#define RL_ALIGN_DEADZONE_RAD 2.356f /*!< 起始电角超过 135° 时先 90° 牵引破 180° 死点 */
#define RL_ALIGN_CURRENT_A 2.00f /*!< 单步预对齐目标电流 (A) */
#define RL_ALIGN_MAX_V 2.00f /*!< 单步预对齐电压上限 (V) */
#define RL_ALIGN_RAMP_TICKS 2000U /*!< 预对齐电流软起时长：100ms */
#define RL_ALIGN_KICK_TICKS 4000U /*!< 90° 破死点牵引时长：200ms */
#define RL_ALIGN_ZERO_TICKS 8000U /*!< 电角拉齐总时长：400ms */
#define RL_ALIGN_DITHER_START_TICKS 2000U /*!< 抖动注入起始时刻：100ms，待电流软起完成后开始 */
#define RL_ALIGN_DITHER_END_TICKS 5000U /*!< 抖动注入结束时刻：250ms，之后纯 0° 保持 */
#define RL_ALIGN_DITHER_PERIOD 400U /*!< 抖动正弦周期：20ms（50Hz） */
#define RL_ALIGN_DITHER_AMP_RAD (FOC_PI / 9.0f) /*!< 抖动电角幅值：20°，破除静摩擦死区 */

/* Private typedef -----------------------------------------------------------*/
/**
  * @brief 辨识内部状态机步骤（保留 0~15 既有编号不变，预对齐步骤追加在末尾）
  */
typedef enum
{
    RL_STEP_IDLE = 0, /*!< 空闲状态 */

    /* 相电阻 Rs 测量：两档电流，每档分升压寻流、稳态等待、均值采样三阶段 */
    RL_STEP_RS_RAMP1, /*!< 第一档：升压寻流 */
    RL_STEP_RS_SETTLE1, /*!< 第一档：稳态等待 */
    RL_STEP_RS_AVG1, /*!< 第一档：均值采样 */
    RL_STEP_RS_RAMP2, /*!< 第二档：升压寻流 */
    RL_STEP_RS_SETTLE2, /*!< 第二档：稳态等待 */
    RL_STEP_RS_AVG2, /*!< 第二档：均值采样 */
    RL_STEP_RS_COMPUTE, /*!< Rs 离线计算 */

    /* d 轴电感 Ld 测量：休止→注入→计算 */
    RL_STEP_LD_REST, /*!< Ld：零电压休止 */
    RL_STEP_LD_INJECT, /*!< Ld：方波注入 */
    RL_STEP_LD_COMPUTE, /*!< Ld：离线计算 */

    /* q 轴电感 Lq 测量：休止→注入→计算 */
    RL_STEP_LQ_REST, /*!< Lq：零电压休止 */
    RL_STEP_LQ_INJECT, /*!< Lq：方波注入 */
    RL_STEP_LQ_COMPUTE, /*!< Lq：离线计算 */

    RL_STEP_DONE, /*!< 全部辨识完成 */
    RL_STEP_FAIL, /*!< 辨识失败 */

    /* 单步 RL 0° 电角预对齐（仅在 |θe0| > 10° 时进入） */
    RL_STEP_ALIGN_KICK, /*!< 90° 电角破死点牵引 */
    RL_STEP_ALIGN_ZERO, /*!< 0° 电角拉齐保持 */
    RL_STEP_ALIGN_REST /*!< 预对齐后零电压滤波休止判稳 */
} RlStep_t;

/* Private variables ---------------------------------------------------------*/
/* volatile 标记：中断与主循环共享变量，防止编译器优化导致读写不一致 */
static volatile RlStep_t step = RL_STEP_IDLE; /*!< 当前状态机步骤 */
static volatile CalibStatus_t rl_status = CALIB_IDLE; /*!< 整体辨识状态 */

static volatile uint32_t tick; /*!< 单阶段计时计数器 */
static uint32_t align_ramp_ticks; /*!< 预对齐软起累计计数 */
static volatile uint16_t quiet_ticks; /*!< 转子静止稳定计时 */
static bool rs_locked; /*!< Rs 测量是否已完成首拍电角度锁定 */
static float align_v; /*!< 预对齐电流调节输出电压 (V) */

/* 休止阶段 5ms 一阶滤波判稳状态（机械角解绕滤波 + αβ 残余电流滤波） */
static float rest_raw_mech; /*!< 上一拍原始机械角 */
static float rest_unwrapped; /*!< 相对休止起点的解绕机械角 */
static float rest_filtered; /*!< 5ms 一阶低通后的机械角 */
static float rest_ref_mech; /*!< 连续静止窗口基准角 */
static float rest_min; /*!< 连续静止窗口最小角偏差 */
static float rest_max; /*!< 连续静止窗口最大角偏差 */
static float rest_ia; /*!< 5ms 一阶低通后的 α 轴残余电流 */
static float rest_ib; /*!< 5ms 一阶低通后的 β 轴残余电流 */

static float v_cmd, sum_i, sum_v, i1, v1; /*!< Rs 测量：电压指令、电流/电压累加、第一档均值 */
static float lock_sin, lock_cos, start_mech; /*!< 锁定电角正余弦与起始机械角（Rs 与 Ls 复用） */
static float ur, ui, ir, ii; /*!< DFT 累加：电压实/虚部、电流实/虚部 */
static float u_pipe_a[2], u_pipe_b[2]; /*!< 2 拍电压延迟管线，对齐电流采样时刻 */
static float cos_lut[RL_LS_PERIOD], minus_sin_lut[RL_LS_PERIOD]; /*!< DFT 正余弦核查表 */
static bool lut_ready = false; /*!< 查表是否已初始化，避免重复计算 */
static float est_rs, est_ld, est_lq; /*!< 辨识结果：相电阻、d 轴电感、q 轴电感 */

/* Private function prototypes -----------------------------------------------*/
static bool FailRL(void);

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  统一失败处理：更新状态，返回 false。
  * @retval false（固定）
  * @note   所有异常分支统一调用，保证失败行为一致
  */
static bool FailRL(void)
{
    rl_status = CALIB_ERR;
    FOC_DMB();
    step = RL_STEP_FAIL;

    return false;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  启动 RL 参数辨识。
  * @param  m 电机结构体指针
  * @retval true  启动成功
  * @retval false 入参非法、编码器方向无效或母线电压不足
  */
bool IdentifyRL_Start(Motor_t *m)
{
    /* 基础参数校验：编码器方向、电零位有效、母线电压足够 */
    if (!m || (m->encoder_sign != 1 && m->encoder_sign != -1) ||
        !isfinite(m->elec_zero) || !isfinite(m->vbus) || m->vbus < 10.0f)
    {
        return false;
    }

    /* 首次运行预计算 DFT 正余弦查表，中断中直接查表，避免调用三角函数 */
    if (!lut_ready)
    {
        for (uint32_t k = 0U; k < RL_LS_PERIOD; ++k)
        {
            float phase = FOC_TWO_PI * (float)k / (float)RL_LS_PERIOD;
            cos_lut[k] = cosf(phase);
            minus_sin_lut[k] = -sinf(phase);
        }
        lut_ready = true;
    }

    /* 初始化所有工作变量 */
    tick = 0U;
    align_ramp_ticks = 0U;
    quiet_ticks = 0U;
    rs_locked = false;
    align_v = 0.0f;
    rest_raw_mech = rest_unwrapped = rest_filtered = 0.0f;
    rest_ref_mech = rest_min = rest_max = 0.0f;
    rest_ia = rest_ib = 0.0f;
    v_cmd = sum_i = sum_v = i1 = v1 = 0.0f;
    lock_sin = lock_cos = start_mech = 0.0f;
    ur = ui = ir = ii = 0.0f;
    u_pipe_a[0] = u_pipe_a[1] = 0.0f;
    u_pipe_b[0] = u_pipe_b[1] = 0.0f;
    est_rs = est_ld = est_lq = 0.0f;

    /* 判断当前电角度：一键紧接零位时 |θe0| <= 10° 直接测 Rs；
       单步在任意停机位置启动时先统一轻对齐到 θe ≈ 0°，保证死区角度口径一致 */
    float theta_e0 = FOC_WrapPi(FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero));
    RlStep_t start_step = RL_STEP_RS_RAMP1;
    if (fabsf(theta_e0) > RL_ALIGN_SKIP_RAD)
    {
        start_step = (fabsf(theta_e0) > RL_ALIGN_DEADZONE_RAD) ? RL_STEP_ALIGN_KICK : RL_STEP_ALIGN_ZERO;
    }

    rl_status = CALIB_RUNNING;
    FOC_DMB();
    step = start_step;

    return true;
}

/**
  * @brief  中止当前 RL 辨识，复位内部状态。
  * @param  m 电机结构体指针（当前未使用，保留接口一致性）
  * @retval None
  */
void IdentifyRL_Abort(Motor_t *m)
{
    (void)m;

    rs_locked = false;
    align_v = 0.0f;
    step = RL_STEP_IDLE;
    if (rl_status == CALIB_RUNNING)
    {
        rl_status = CALIB_IDLE;
    }
}

/**
  * @brief  RL 辨识高速步进处理：推进状态机并输出 αβ 轴电压指令。
  * @param  m 电机结构体指针（只读）
  * @param  u_alpha 输出：α 轴电压指令 (V)
  * @param  u_beta 输出：β 轴电压指令 (V)
  * @retval true  辨识进行中
  * @retval false 辨识结束（成功或失败）
  * @note   20kHz 中断调用
  */
bool IdentifyRL_FastTick(const Motor_t *m, float *u_alpha, float *u_beta)
{
    *u_alpha = 0.0f;
    *u_beta = 0.0f;

    /* 完成/失败/空闲状态处理 */
    if (step == RL_STEP_DONE)
    {
        return false;
    }
    if (step == RL_STEP_FAIL || step == RL_STEP_IDLE)
    {
        return FailRL();
    }

    /* 软过流保护：三相电流任一超限，立即终止 */
    if (fabsf(m->ia) > IDENT_RL_CURRENT_LIMIT_A ||
        fabsf(m->ib) > IDENT_RL_CURRENT_LIMIT_A ||
        fabsf(m->ic) > IDENT_RL_CURRENT_LIMIT_A)
    {
        return FailRL();
    }

    /* 2 拍电压延迟管线：取出与当前电流对应的实际施加电压。
       PWM 双缓冲 + 采样延迟：当前采样的电流，对应 2 拍前下发的电压指令 */
    float u_app_a = u_pipe_a[0];
    float u_app_b = u_pipe_b[0];
    float u_cmd_a = 0.0f, u_cmd_b = 0.0f;

    /* 状态机分支处理 */
    switch (step)
    {
        /* ---------- 单步预对齐：90° 破死点 / 0° 电角轻吸合 ---------- */
        case RL_STEP_ALIGN_KICK:
        case RL_STEP_ALIGN_ZERO:
        {
            bool is_kick = (step == RL_STEP_ALIGN_KICK);
            float s = is_kick ? 1.0f : 0.0f;
            float c = is_kick ? 0.0f : 1.0f;

            /* 0° 拉齐中段叠加衰减正弦抖动电角，破除静摩擦死区，包络线性收敛到 0 */
            if (!is_kick && tick >= RL_ALIGN_DITHER_START_TICKS &&
                tick < RL_ALIGN_DITHER_END_TICKS)
            {
                uint32_t elapsed = tick - RL_ALIGN_DITHER_START_TICKS;
                float phase = (float)(elapsed % RL_ALIGN_DITHER_PERIOD) *
                              (FOC_TWO_PI / (float)RL_ALIGN_DITHER_PERIOD);
                float envelope = (float)(RL_ALIGN_DITHER_END_TICKS - tick) /
                                 (float)(RL_ALIGN_DITHER_END_TICKS - RL_ALIGN_DITHER_START_TICKS);
                float angle = RL_ALIGN_DITHER_AMP_RAD * envelope * sinf(phase);
                FOC_SinCos(FOC_WrapAngle(angle), &s, &c);
            }

            float i_a, i_b, i_d, i_q;
            FOC_Clarke(m->ia, m->ib, &i_a, &i_b);
            FOC_Park(i_a, i_b, s, c, &i_d, &i_q);

            if (align_ramp_ticks < RL_ALIGN_RAMP_TICKS)
            {
                align_ramp_ticks++;
            }
            float target_i = RL_ALIGN_CURRENT_A * ((float)align_ramp_ticks / (float)RL_ALIGN_RAMP_TICKS);
            float v_lim = fminf(IDENT_RS_MAX_V, RL_ALIGN_MAX_V);
            align_v = FOC_Clamp(align_v + (target_i - i_d) * 10.0f * FAST_LOOP_DT, 0.0f, v_lim);

            if (is_kick)
            {
                if (++tick >= RL_ALIGN_KICK_TICKS)
                {
                    tick = 0U;
                    step = RL_STEP_ALIGN_ZERO;
                }
                u_cmd_a = align_v * c;
                u_cmd_b = align_v * s;
            }
            else
            {
                if (++tick >= RL_ALIGN_ZERO_TICKS)
                {
                    align_v = 0.0f;
                    tick = 0U;
                    quiet_ticks = 0U;
                    step = RL_STEP_ALIGN_REST;
                }
                else
                {
                    u_cmd_a = align_v * c;
                    u_cmd_b = align_v * s;
                }
            }
            break;
        }

        /* ---------- 相电阻 Rs 测量：两档三阶段 ---------- */
        case RL_STEP_RS_RAMP1:
        case RL_STEP_RS_SETTLE1:
        case RL_STEP_RS_AVG1:
        case RL_STEP_RS_RAMP2:
        case RL_STEP_RS_SETTLE2:
        case RL_STEP_RS_AVG2:
        {
            /* 首拍锁定测量轴与起始机械角：保持固定定子磁场方向，
               利用 d 轴磁刚度锁住转子，防止实时追随角度引发自换向滑移 */
            if (!rs_locked)
            {
                /* Rs 测量统一对齐定子 α 轴（θ=0），与转子位置无关，保证两档口径一致 */
                lock_sin = 0.0f;
                lock_cos = 1.0f;
                start_mech = m->mech_angle;
                rs_locked = true;
            }

            /* 转子位移保护：防止零位误差或外力导致转子滑移污染 ΔU/ΔI 与后续 Ld/Lq */
            if (fabsf(FOC_WrapPi(m->mech_angle - start_mech)) > IDENT_LS_MAX_MOVE_RAD)
            {
                return FailRL();
            }

            /* 按锁定电角度做电流坐标变换 */
            float i_a, i_b, i_d, i_q;
            FOC_Clarke(m->ia, m->ib, &i_a, &i_b);
            FOC_Park(i_a, i_b, lock_sin, lock_cos, &i_d, &i_q);

            /* 子阶段 1：升压寻流 */
            if (step == RL_STEP_RS_RAMP1 || step == RL_STEP_RS_RAMP2)
            {
                float target_i = (step == RL_STEP_RS_RAMP1) ? IDENT_RS_I1_A : IDENT_RS_I2_A;

                if (i_d < target_i)
                {
                    v_cmd += IDENT_RS_SLEW_V_S * FAST_LOOP_DT;
                }

                if (v_cmd > IDENT_RS_MAX_V || ++tick > RL_RS_RAMP_TIMEOUT)
                {
                    return FailRL();
                }

                if (i_d >= target_i)
                {
                    tick = 0U;
                    step = (step == RL_STEP_RS_RAMP1) ? RL_STEP_RS_SETTLE1 : RL_STEP_RS_SETTLE2;
                }
            }
            /* 子阶段 2：稳态等待 */
            else if (step == RL_STEP_RS_SETTLE1 || step == RL_STEP_RS_SETTLE2)
            {
                if (++tick >= RL_RS_SETTLE_TICKS)
                {
                    tick = 0U;
                    sum_i = sum_v = 0.0f;
                    step = (step == RL_STEP_RS_SETTLE1) ? RL_STEP_RS_AVG1 : RL_STEP_RS_AVG2;
                }
            }
            /* 子阶段 3：稳态均值采样 */
            else
            {
                float u_d, u_q;
                FOC_Park(u_app_a, u_app_b, lock_sin, lock_cos, &u_d, &u_q);
                sum_i += i_d;
                sum_v += u_d;

                if (++tick >= RL_RS_AVG_TICKS)
                {
                    if (step == RL_STEP_RS_AVG1)
                    {
                        i1 = sum_i / (float)RL_RS_AVG_TICKS;
                        v1 = sum_v / (float)RL_RS_AVG_TICKS;
                        tick = 0U;
                        step = RL_STEP_RS_RAMP2;
                    }
                    else
                    {
                        v_cmd = 0.0f;
                        FOC_DMB();
                        step = RL_STEP_RS_COMPUTE;
                    }
                }
            }

            /* 非计算阶段，沿锁定 d 轴输出直流电压指令（q 轴为 0） */
            if (step != RL_STEP_RS_COMPUTE)
            {
                FOC_InvPark(v_cmd, 0.0f, lock_sin, lock_cos, &u_cmd_a, &u_cmd_b);
            }
            break;
        }

        /* ---------- 零电压休止 + 5ms 滤波判稳（预对齐后 / Ld 前 / Lq 前共用） ---------- */
        case RL_STEP_ALIGN_REST:
        case RL_STEP_LD_REST:
        case RL_STEP_LQ_REST:
        {
            /* 休止首拍初始化滤波器状态 */
            if (tick == 0U)
            {
                rest_raw_mech = m->mech_angle;
                rest_unwrapped = 0.0f;
                rest_filtered = 0.0f;
                rest_ia = 0.0f;
                rest_ib = 0.0f;
                quiet_ticks = 0U;
            }

            /* 解绕机械角 + 5ms 一阶低通滤波，抑制编码器量化抖动 */
            rest_unwrapped += FOC_WrapPi(m->mech_angle - rest_raw_mech);
            rest_raw_mech = m->mech_angle;
            rest_filtered += RL_REST_LPF_ALPHA * (rest_unwrapped - rest_filtered);

            /* αβ 残余电流 5ms 一阶低通滤波 */
            float i_a, i_b;
            FOC_Clarke(m->ia, m->ib, &i_a, &i_b);
            rest_ia += RL_REST_LPF_ALPHA * (i_a - rest_ia);
            rest_ib += RL_REST_LPF_ALPHA * (i_b - rest_ib);

            /* 休止最长等待超时保护 */
            if (++tick > RL_REST_MAX_TICKS)
            {
                return FailRL();
            }

            /* 最短休止时间未到，继续等待 */
            if (tick < RL_REST_TICKS)
            {
                break;
            }

            /* 滤波残余电流模长超限，重置静止计数继续等待 */
            if ((rest_ia * rest_ia + rest_ib * rest_ib) >= (RL_REST_CURRENT_MAX_A * RL_REST_CURRENT_MAX_A))
            {
                quiet_ticks = 0U;
                break;
            }

            /* 连续 10ms 滤波机械角峰峰值判稳 */
            if (quiet_ticks == 0U)
            {
                rest_ref_mech = rest_filtered;
                rest_min = 0.0f;
                rest_max = 0.0f;
            }
            float delta = rest_filtered - rest_ref_mech;
            rest_min = fminf(rest_min, delta);
            rest_max = fmaxf(rest_max, delta);
            if ((rest_max - rest_min) >= RL_REST_ANGLE_PP_RAD)
            {
                quiet_ticks = 0U;
                break;
            }
            if (++quiet_ticks < RL_REST_QUIET_TICKS)
            {
                break;
            }
            quiet_ticks = 0U;

            /* 预对齐休止结束：进入 Rs 第一档升压 */
            if (step == RL_STEP_ALIGN_REST)
            {
                tick = 0U;
                rs_locked = false;
                v_cmd = 0.0f;
                step = RL_STEP_RS_RAMP1;
                break;
            }

            /* Ld / Lq 休止结束：冻结当前转子电角度，进入方波注入 */
            float theta_e = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * m->mech_angle - m->elec_zero);
            FOC_SinCos(theta_e, &lock_sin, &lock_cos);

            start_mech = m->mech_angle;
            tick = 0U;
            ur = ui = ir = ii = 0.0f;

            bool is_d = (step == RL_STEP_LD_REST);
            step = is_d ? RL_STEP_LD_INJECT : RL_STEP_LQ_INJECT;
            FOC_InvPark(is_d ? IDENT_LS_V : 0.0f, is_d ? 0.0f : IDENT_LS_V,
                        lock_sin, lock_cos, &u_cmd_a, &u_cmd_b);
            break;
        }

        /* ---------- 电感测量：方波注入 + DFT 累加 ---------- */
        case RL_STEP_LD_INJECT:
        case RL_STEP_LQ_INJECT:
        {
            if (fabsf(FOC_WrapPi(m->mech_angle - start_mech)) > IDENT_LS_MAX_MOVE_RAD)
            {
                return FailRL();
            }

            float i_a, i_b, i_d, i_q, u_d, u_q;
            FOC_Clarke(m->ia, m->ib, &i_a, &i_b);
            FOC_Park(i_a, i_b, lock_sin, lock_cos, &i_d, &i_q);
            FOC_Park(u_app_a, u_app_b, lock_sin, lock_cos, &u_d, &u_q);

            bool is_d = (step == RL_STEP_LD_INJECT);

            if (tick >= RL_LS_WARM_TICKS)
            {
                uint32_t k = tick % RL_LS_PERIOD;
                float u = is_d ? u_d : u_q;
                float i = is_d ? i_d : i_q;
                ur += u * cos_lut[k];
                ui += u * minus_sin_lut[k];
                ir += i * cos_lut[k];
                ii += i * minus_sin_lut[k];
            }

            if (++tick >= RL_LS_TOTAL_TICKS)
            {
                FOC_DMB();
                step = is_d ? RL_STEP_LD_COMPUTE : RL_STEP_LQ_COMPUTE;
            }
            else
            {
                float u_next = ((tick % RL_LS_PERIOD) < (RL_LS_PERIOD / 2U)) ? IDENT_LS_V : -IDENT_LS_V;
                FOC_InvPark(is_d ? u_next : 0.0f, is_d ? 0.0f : u_next,
                            lock_sin, lock_cos, &u_cmd_a, &u_cmd_b);
            }
            break;
        }

        /* ---------- 计算阶段：中断内不处理，等待主循环解算 ---------- */
        case RL_STEP_RS_COMPUTE:
        case RL_STEP_LD_COMPUTE:
        case RL_STEP_LQ_COMPUTE:
            break;

        default:
            return FailRL();
    }

    /* 更新电压指令与延迟管线：旧值弹出，新值压入 */
    *u_alpha = u_cmd_a;
    *u_beta = u_cmd_b;
    u_pipe_a[0] = u_pipe_a[1];
    u_pipe_b[0] = u_pipe_b[1];
    u_pipe_a[1] = u_cmd_a;
    u_pipe_b[1] = u_cmd_b;

    return true;
}

/**
  * @brief  RL 辨识离线解算：执行大计算量的参数求解。
  * @param  m 电机结构体指针
  * @retval None
  * @note   主循环低优先级调用，不占用中断时间；
  *         解算在开中断状态完成，结果关中断原子提交，防止与急停/中止竞态
  */
void IdentifyRL_Process(Motor_t *m)
{
    if (!m || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    /* 快照当前步骤：解算期间中断可能推进/中止状态，提交前再校验 */
    RlStep_t cur_step = step;

    /* 1. 相电阻 Rs 解算：两档均值两点法 ΔU/ΔI */
    if (cur_step == RL_STEP_RS_COMPUTE)
    {
        FOC_DMB();

        float i2 = sum_i / (float)RL_RS_AVG_TICKS;
        float v2 = sum_v / (float)RL_RS_AVG_TICKS;
        float di = i2 - i1;
        float dv = v2 - v1;

        float rs = (di > 0.10f) ? (dv / di) : 0.0f;
        bool ok = (isfinite(rs) && dv > 0.0f && rs >= 0.02f && rs <= 5.0f);

        /* 关中断原子提交：确认仍处于校准且步骤未被抢占后才写入结果 */
        uint32_t crit = FOC_CritEnter();
        if (m->state == MOTOR_STATE_CALIB && step == RL_STEP_RS_COMPUTE)
        {
            if (ok)
            {
                est_rs = rs;
                tick = 0U;
                quiet_ticks = 0U;
                FOC_DMB();
                step = RL_STEP_LD_REST;
            }
            else
            {
                FailRL();
            }
        }
        FOC_CritExit(crit);
    }
    /* 2. 电感 Ld/Lq 解算：基波 DFT + ZOH 模型反推 */
    else if (cur_step == RL_STEP_LD_COMPUTE || cur_step == RL_STEP_LQ_COMPUTE)
    {
        FOC_DMB();

        float den = ir * ir + ii * ii;
        float l = 0.0f;
        bool ok = false;

        /* 逐级校验：DFT 幅值 → 基波阻抗 → 衰减系数 → 电感范围，任一不满足判失败 */
        if (isfinite(den) && den >= 1.0f)
        {
            float i_amp = 2.0f * sqrtf(den) / (float)RL_LS_FIT_TICKS;
            float u_amp = 2.0f * hypotf(ur, ui) / (float)RL_LS_FIT_TICKS;

            if (i_amp >= 0.08f && u_amp >= 0.05f)
            {
                float r_ac = (ur * ir + ui * ii) / den;
                float x_ac = (ui * ir - ur * ii) / den;
                float sin_wt = sinf(FOC_TWO_PI / (float)RL_LS_PERIOD);
                float a = x_ac / (x_ac + est_rs * sin_wt);

                if (isfinite(r_ac) && r_ac > 0.0f && r_ac < RL_LS_MAX_R_AC_OHM &&
                    isfinite(a) && a > 0.0f && a < 1.0f)
                {
                    l = -est_rs * FAST_LOOP_DT / logf(a);
                    ok = (isfinite(l) && l >= 5.0e-6f && l <= 20.0e-3f);
                }
            }
        }

        /* 关中断原子提交：确认仍处于校准且步骤未被抢占后才写入结果 */
        uint32_t crit = FOC_CritEnter();
        if (m->state == MOTOR_STATE_CALIB && step == cur_step)
        {
            if (!ok)
            {
                FailRL();
            }
            else if (cur_step == RL_STEP_LD_COMPUTE)
            {
                /* Ld 完成，进入 Lq 休止 */
                est_ld = l;
                tick = 0U;
                quiet_ticks = 0U;
                FOC_DMB();
                step = RL_STEP_LQ_REST;
            }
            else
            {
                /* Lq 完成：写入全部参数并刷新电流环 PI，辨识成功 */
                est_lq = l;
                m->rs = est_rs;
                m->ld = est_ld;
                m->lq = est_lq;
                Motor_UpdateCurrentPI(m);

                rl_status = CALIB_OK;
                FOC_DMB();
                step = RL_STEP_DONE;
            }
        }
        FOC_CritExit(crit);
    }
}

/**
  * @brief  获取当前 RL 辨识状态。
  * @retval 校准状态（空闲/运行中/成功/失败）
  */
CalibStatus_t IdentifyRL_GetStatus(void)
{
    return rl_status;
}

/**
  * @brief  获取 RL 辨识结果。
  * @param  rs 输出：相电阻 Rs (Ω)（可传 NULL 忽略）
  * @param  ld 输出：d 轴电感 Ld (H)（可传 NULL 忽略）
  * @param  lq 输出：q 轴电感 Lq (H)（可传 NULL 忽略）
  * @retval None
  */
void IdentifyRL_GetResult(float *rs, float *ld, float *lq)
{
    if (rs)
    {
        *rs = est_rs;
    }
    if (ld)
    {
        *ld = est_ld;
    }
    if (lq)
    {
        *lq = est_lq;
    }
}

#else

/* Exported functions (功能禁用时的空实现) ------------------------------------*/

/**
  * @brief 功能禁用：启动辨识直接返回失败。
  */
bool IdentifyRL_Start(Motor_t *m)
{
    (void)m;
    return false;
}

/**
  * @brief 功能禁用：中止辨识为空操作。
  */
void IdentifyRL_Abort(Motor_t *m)
{
    (void)m;
}

/**
  * @brief 功能禁用：高速步进输出零电压并返回结束。
  */
bool IdentifyRL_FastTick(const Motor_t *m, float *u_alpha, float *u_beta)
{
    (void)m;
    *u_alpha = 0.0f;
    *u_beta = 0.0f;
    return false;
}

/**
  * @brief 功能禁用：离线解算为空操作。
  */
void IdentifyRL_Process(Motor_t *m)
{
    (void)m;
}

/**
  * @brief 功能禁用：状态恒为空闲。
  */
CalibStatus_t IdentifyRL_GetStatus(void)
{
    return CALIB_IDLE;
}

/**
  * @brief 功能禁用：结果输出为空操作。
  */
void IdentifyRL_GetResult(float *rs, float *ld, float *lq)
{
    (void)rs;
    (void)ld;
    (void)lq;
}

#endif /* ENABLE_IDENTIFY_RL */