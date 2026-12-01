/**
  ******************************************************************************
  * @file    motor_calib.c
  * @brief   校准任务串行调度器实现。
  *          执行顺序（一键全流程）：ZERO → 100ms 休止 → RL → 100ms 休止 → FLUX。
  * @note    中断侧只做轻量步进与计时，大计算量解算与下一阶段初始化全部
  *          放在主循环 Process 中执行；跨上下文共享变量用 volatile + __DMB()
  *          保证可见性，状态切换关中断原子执行。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "motor_calib.h"
#include "motor_config.h"
#include "foc_math.h"
#include "calib_zero.h"
#include "identify_rl.h"
#include "identify_flux.h"
#include "foc_port.h"
#include <math.h>

/* Private variables ---------------------------------------------------------*/
static volatile SeqState_t seq_state = MSEQ_IDLE; /*!< 串行调度器内部状态 */
static volatile CalibTask_t active_task = CALIB_NONE; /*!< 当前正在执行的校准任务 */
static volatile CalibTask_t next_task = CALIB_NONE; /*!< 下一个待启动的校准任务（全流程模式用） */
static volatile CalibStatus_t overall_status = CALIB_IDLE; /*!< 整体校准状态（对外查询用） */
static volatile uint8_t next_ready = 0U; /*!< 休止结束标志：中断置位，主循环启动下一阶段 */
static volatile bool seq_all = false; /*!< 是否为一键全流程校准模式 */
static uint32_t pause_ticks = 0U; /*!< 阶段间休止计时器 */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  启动单步或一键全套校准任务。
  * @param  m 电机结构体指针
  * @param  task 校准任务类型（单步任务或全套任务）
  * @retval true  启动成功
  * @retval false 入参非法、任务启动失败或全流程安全校验未通过
  * @note   需在关中断的上下文下调用，保证状态初始化的原子性
  */
bool MotorCalib_Start(Motor_t *m, CalibTask_t task)
{
    if (!m || task == CALIB_NONE)
    {
        return false;
    }

    bool ok = false;
    seq_all = false;
    next_task = CALIB_NONE;
    next_ready = 0U;
    pause_ticks = 0U;

    switch (task)
    {
        /* 单步：电零位校准 */
        case CALIB_ZERO:
            ok = CalibZero_Start(m);
            if (ok)
            {
                active_task = CALIB_ZERO;
            }
            break;

        /* 单步：电阻电感 RL 辨识 */
        case CALIB_RL:
            ok = IdentifyRL_Start(m);
            if (ok)
            {
                active_task = CALIB_RL;
            }
            break;

        /* 单步：永磁磁链辨识 */
        case CALIB_FLUX:
            ok = IdentifyFlux_Start(m);
            if (ok)
            {
                active_task = CALIB_FLUX;
            }
            break;

        /* 一键全流程：零位 → RL → 磁链 串行执行 */
        case CALIB_ALL:
#if ENABLE_CALIB_ZERO && ENABLE_IDENTIFY_RL && ENABLE_IDENTIFY_FLUX
            /* 安全校验：电机必须处于近静止状态才能启动全流程 */
            if (!isfinite(m->speed_rpm) || fabsf(m->speed_rpm) > IDENT_FLUX_STOP_RPM)
            {
                return false;
            }

            ok = CalibZero_Start(m);
            if (ok)
            {
                /* 标记为全流程模式，从第一步零位校准开始 */
                seq_all = true;
                active_task = CALIB_ZERO;
            }
#endif
            break;

        default:
            return false;
    }

    if (!ok)
    {
        return false;
    }

    /* 内存屏障：保证所有变量写入完成后，再更新运行状态，避免中断读到半就绪状态 */
    overall_status = CALIB_RUNNING;
    FOC_DMB();
    seq_state = MSEQ_RUN;

    return true;
}

/**
  * @brief  统一中止当前所有校准任务，恢复用户状态。
  * @param  m 电机结构体指针
  * @retval None
  * @note   由电机禁用、紧急停机等流程统一调用，保证异常退出时状态可恢复
  */
void MotorCalib_Abort(Motor_t *m)
{
    /* 依次中止所有子模块 */
    CalibZero_Abort(m);
    IdentifyRL_Abort(m);
    IdentifyFlux_Abort(m);

    /* 清空所有调度状态 */
    seq_state = MSEQ_IDLE;
    active_task = CALIB_NONE;
    next_task = CALIB_NONE;
    seq_all = false;
    next_ready = 0U;
    pause_ticks = 0U;

    /* 更新对外状态 */
    if (overall_status == CALIB_RUNNING)
    {
        overall_status = CALIB_IDLE;
    }
}

/**
  * @brief  查询当前活跃校准是否复用标准速度/电流闭环。
  * @retval true  闭环型校准（如磁链辨识）
  * @retval false 开环电压注入型校准（如零位、RL 辨识）
  * @note   主控制流程根据此标志决定是否执行标准电流环/速度环运算
  */
bool MotorCalib_UsesClosedLoop(void)
{
    return (seq_state == MSEQ_RUN && active_task == CALIB_FLUX);
}

/**
  * @brief  电压注入型校准步进处理（零位、RL 辨识）。
  * @param  m 电机结构体指针
  * @param  raw_angle 原始机械角度 (rad)
  * @param  u_alpha 输出：α 轴电压指令 (V)
  * @param  u_beta 输出：β 轴电压指令 (V)
  * @retval true  正常运行（含阶段间休止）
  * @retval false 校准结束或异常，需关管停机
  * @note   20kHz 高速中断调用
  */
bool MotorCalib_FastVoltageTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta)
{
    *u_alpha = 0.0f;
    *u_beta = 0.0f;

    /* 中止请求或空闲状态：复位后返回结束 */
    if (seq_state == MSEQ_ABORT_REQ || seq_state == MSEQ_IDLE)
    {
        seq_state = MSEQ_IDLE;
        active_task = CALIB_NONE;
        seq_all = false;
        return false;
    }

    /* 阶段间休止状态：计时，到点置位就绪标志 */
    if (seq_state == MSEQ_WAIT_NEXT)
    {
        if (pause_ticks < CALIB_SEQ_PAUSE_TICKS)
        {
            if (++pause_ticks >= CALIB_SEQ_PAUSE_TICKS)
            {
                /* 休止完成，通知主循环启动下一阶段 */
                FOC_DMB();
                next_ready = 1U;
            }
        }
        return true;
    }

    /* 分发调用对应子任务的高速中断处理 */
    bool running = false;
    if (active_task == CALIB_ZERO)
    {
        running = CalibZero_FastTick(m, raw_angle, u_alpha, u_beta);
    }
    else if (active_task == CALIB_RL)
    {
        running = IdentifyRL_FastTick(m, u_alpha, u_beta);
    }

    /* 子任务仍在运行，正常返回 */
    if (running)
    {
        return true;
    }

    /* 子任务已结束：读取子任务状态 */
    CalibStatus_t sub = (active_task == CALIB_ZERO) ? CalibZero_GetStatus() : IdentifyRL_GetStatus();

    /* 全流程模式：当前步骤成功，则进入阶段间休止，准备下一步
       执行顺序：ZERO → 100ms 休止 → RL → 100ms 休止 → FLUX */
    if (seq_all && sub == CALIB_OK && (active_task == CALIB_ZERO || active_task == CALIB_RL))
    {
        m->pos_inited = false;
        m->speed_rpm = 0.0f;

        /* 确定下一个任务，切入等待下一阶段状态 */
        next_task = (active_task == CALIB_ZERO) ? CALIB_RL : CALIB_FLUX;
        pause_ticks = 0U;
        next_ready = 0U;
        FOC_DMB();
        seq_state = MSEQ_WAIT_NEXT;
        return true;
    }

    /* 非全流程或子任务失败：校准整体结束 */
    overall_status = sub;
    seq_state = MSEQ_IDLE;
    active_task = CALIB_NONE;
    seq_all = false;

    return false;
}

/**
  * @brief  闭环型校准前置步进（磁链辨识专用）。
  * @param  m 电机结构体指针
  * @retval true  正常运行
  * @retval false 校准结束或异常
  * @note   20kHz 中断调用，位于电流环运算之前，更新转速目标、维护状态机
  */
bool MotorCalib_FastPreTick(Motor_t *m)
{
    /* 仅运行状态且为磁链辨识时处理 */
    if (seq_state != MSEQ_RUN || active_task != CALIB_FLUX)
    {
        return false;
    }

    if (IdentifyFlux_PreTick(m))
    {
        return true;
    }

    /* 磁链辨识结束：更新整体状态 */
    overall_status = IdentifyFlux_GetStatus();
    seq_state = MSEQ_IDLE;
    active_task = CALIB_NONE;
    seq_all = false;

    return false;
}

/**
  * @brief  闭环型校准后置数据采集。
  * @param  m 电机结构体指针
  * @param  sin_t 当前电角度正弦值
  * @param  cos_t 当前电角度余弦值
  * @retval None
  * @note   20kHz 中断调用，位于电流环计算完成、死区补偿之后，SVPWM 生成之前
  */
void MotorCalib_FastPostTick(Motor_t *m, float sin_t, float cos_t)
{
    if (seq_state == MSEQ_RUN && active_task == CALIB_FLUX)
    {
        IdentifyFlux_PostTick(m, sin_t, cos_t);
    }
}

/**
  * @brief  闭环校准的速度环运算。
  * @param  m 电机结构体指针
  * @retval None
  * @note   1kHz 低速环调用，仅磁链辨识生效，执行标准速度 PI 控制输出 q 轴电流指令
  */
void MotorCalib_SlowLoop(Motor_t *m)
{
    /* 非闭环模式直接跳过 */
    if (!MotorCalib_UsesClosedLoop())
    {
        return;
    }

    /* 转速指令限幅 + 斜坡平滑过渡，避免阶跃冲击 */
    float vel_cmd = FOC_Clamp(m->target_vel, 0.0f, IDENT_FLUX_SPEED_LIMIT_RPM);
    m->vel_ref = FOC_RampTo(m->vel_ref, vel_cmd, SPEED_ACCEL_RPM_S * SLOW_LOOP_DT);

    /* 速度 PI 控制器计算，q 轴电流指令限幅 */
    float iq_pi = PID_Step(&m->pid_speed, m->vel_ref - m->speed_rpm, SLOW_LOOP_DT);
    float iq_ref = FOC_Clamp(iq_pi, -MOTOR_MAX_CURRENT_A, MOTOR_MAX_CURRENT_A);

    /* 关中断原子写入：避免与高速中断产生竞态 */
    uint32_t crit = FOC_CritEnter();
    if (m->state == MOTOR_STATE_CALIB && MotorCalib_UsesClosedLoop())
    {
        m->target_iq = iq_ref;
    }
    FOC_CritExit(crit);
}

/**
  * @brief  离线参数解算 + 全流程阶段切换。
  * @param  m 电机结构体指针
  * @retval None
  * @note   主循环调用，大计算量运算全部在此执行，不占用中断时间
  */
void MotorCalib_Process(Motor_t *m)
{
    if (!m || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    /* 1. 处理全流程校准的阶段切换（在主循环安全初始化下一阶段） */
    if (seq_state == MSEQ_WAIT_NEXT && next_ready != 0U)
    {
        FOC_DMB();
        CalibTask_t target = next_task;

        /* 下一阶段：RL 电阻电感辨识 */
        if (target == CALIB_RL)
        {
            bool ok = IdentifyRL_Start(m);

            /* 关中断原子更新状态，避免与高速中断产生竞态 */
            uint32_t crit = FOC_CritEnter();
            /* 二次校验：状态未变化才执行更新 */
            if (m->state == MOTOR_STATE_CALIB && seq_state == MSEQ_WAIT_NEXT && next_ready != 0U)
            {
                next_ready = 0U;
                if (ok)
                {
                    active_task = CALIB_RL;
                    seq_state = MSEQ_RUN;
                }
                else
                {
                    overall_status = CALIB_ERR;
                    seq_state = MSEQ_ABORT_REQ;
                }
            }
            else if (ok)
            {
                /* 状态已变更，回滚刚启动的 RL 辨识 */
                IdentifyRL_Abort(m);
            }
            FOC_CritExit(crit);
        }
        /* 下一阶段：磁链辨识 */
        else if (target == CALIB_FLUX)
        {
            uint32_t crit = FOC_CritEnter();
            if (m->state == MOTOR_STATE_CALIB && seq_state == MSEQ_WAIT_NEXT && next_ready != 0U)
            {
                next_ready = 0U;

                /* 复位控制器，避免历史积分值导致冲击 */
                Motor_ResetControllers(m);
                m->target_iq = 0.0f;

                if (IdentifyFlux_Start(m))
                {
                    active_task = CALIB_FLUX;
                    seq_state = MSEQ_RUN;
                }
                else
                {
                    overall_status = CALIB_ERR;
                    seq_state = MSEQ_ABORT_REQ;
                }
            }
            FOC_CritExit(crit);
        }
        return;
    }

    /* 2. 执行当前活跃任务的离线解算 */
    if (seq_state != MSEQ_RUN)
    {
        return;
    }

    if (active_task == CALIB_RL)
    {
        IdentifyRL_Process(m);
    }
    else if (active_task == CALIB_FLUX)
    {
        IdentifyFlux_Process(m);
    }
}

/**
  * @brief  查询整体校准状态。
  * @retval 当前校准状态（空闲、运行中、成功、失败）
  */
CalibStatus_t MotorCalib_GetStatus(void)
{
    return overall_status;
}

/**
  * @brief  查询当前活跃的子校准任务。
  * @retval 当前正在执行的校准任务 ID
  */
CalibTask_t MotorCalib_GetActiveTask(void)
{
    return active_task;
}