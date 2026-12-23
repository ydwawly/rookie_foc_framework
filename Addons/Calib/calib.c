/**
  * @file calib.c
  * @brief 静态参数一键辨识（电零位与方向 -> 相电阻 Rs -> 直轴电感 Ld -> 交轴电感 Lq -> 回写重算 PI）
  * @note 执行架构：
  *       1. Calib_FastTick_20kHz() 在 20 kHz ADC 中断中运行激励与采样；
  *       2. Calib_Process() 在主循环中负责过温/编码器慢保护，并在末阶段完成参数回写与 4 次 expf() PI 重算，
  *          避免在快环中断内执行重数学函数。
  */

/* Includes */
#include "calib.h"
#include "motor_config.h"
#include "foc_math.h"
#include "foc_port.h"
#include "bsp_adc.h"
#include "bsp_config.h"
#include "bsp_encoder.h"
#include "bsp_pwm.h"
#include <math.h>
#include <string.h>

/* 对外全局变量 */
CalibResult_t calib_res; /*!< 辨识结果与状态快照（可在 Live Watch 观察并抄回 motor_config.h） */

/* 私有常量与变量 */
/* 编译期常量 sin(2π / 20)（1 kHz 方波 @ 20 kHz 采样），避免在快环末拍调用 sinf() */
#define CALIB_LS_SIN_OMEGA_TS 0.3090169944f
/* 双向电零位复相量相干度下限：正常电机 > 0.95，用于拦截扫圈卡死或填错 MOTOR_POLE_PAIRS */
#define CALIB_STAGE_ZERO_MIN_COHERENCE 0.75f
_Static_assert(LS_PERIOD == 20U, "Update CALIB_LS_SIN_OMEGA_TS for the new period");

static volatile CalibStage_t stage = CALIB_STAGE_IDLE; /*!< 当前辨识大阶段（中断与主循环共享） */
static Motor_t *calib_motor = NULL; /*!< 当前绑定的电机句柄 */
static uint32_t rest_cnt = 0U; /*!< 相邻实验间的 0 V 休止倒计时，等待相电流彻底泄放归零 (ticks) */
static float u_delay_alpha[2]; /*!< 历史 2 拍 α 轴电压指令 [0]=u[k-2], [1]=u[k-1]，用于对齐 PWM-to-ADC 延时 */
static float u_delay_beta[2]; /*!< 历史 2 拍 β 轴电压指令 [0]=u[k-2], [1]=u[k-1] */
static CalibZero_t zero; /*!< 实验 1（电零位与编码器方向）运行上下文 */
static CalibRs_t rs; /*!< 实验 2（双档差分相电阻 Rs）运行上下文 */
static CalibLs_t ls; /*!< 实验 3（1 kHz 方波电感 Ld/Lq）运行上下文 */

/* 私有函数声明 */
static void Calib_Fail(void);
static CalibTick_t Calib_RunZero(float raw_angle, float i_alpha, float i_beta,
                                 float *u_alpha, float *u_beta);
static CalibTick_t Calib_RunRs(float mech, float i_alpha, float u_app_alpha, float *u_alpha);
static CalibTick_t Calib_RunLs(float mech, float i_alpha, float i_beta,
                               float u_app_alpha, float u_app_beta,
                               float *u_alpha, float *u_beta);

/* 对外函数 */

/**
  * @brief 启动静态参数一键辨识（电零位 -> Rs -> Ld -> Lq）
  * @param m 电机句柄
  * @retval true 启动成功并已切入 MOTOR_STATE_CALIB；false 状态、保护或硬件门极条件不满足
  * @note 极对数依赖 motor_config.h 中的 MOTOR_POLE_PAIRS，启动前请确认转子可自由转动一整圈
  */
bool Calib_StartStatic(Motor_t *m)
{
    /* 1. 临界区外快速预检：仅允许从无故障待命态启动 */
    if (m == NULL || m->state != MOTOR_STATE_IDLE ||
        m->fault_code != FAULT_NONE || stage != CALIB_STAGE_IDLE)
    {
        return false;
    }

    /* 2. 启动前硬件体检：正向有效区间取反以拦截 NaN */
    float vbus = Bsp_ADC_GetVbus();
    float temp_c = Bsp_ADC_GetTempC();
    if (!(vbus >= PROTECT_VBUS_MIN_V && vbus <= PROTECT_VBUS_MAX_V) ||
        !(temp_c <= PROTECT_TEMP_MAX_C) || !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS))
    {
        return false;
    }

    /* 3. 短临界区内原子复核、解锁三相桥并初始化辨识上下文 */
    uint32_t irq = FOC_CritEnter();
    if (m->state != MOTOR_STATE_IDLE || m->fault_code != FAULT_NONE ||
        stage != CALIB_STAGE_IDLE || !Bsp_PWM_Enable())
    {
        FOC_CritExit(irq);
        return false;
    }

    memset(&calib_res, 0, sizeof(calib_res));
    memset(&zero, 0, sizeof(zero));
    memset(u_delay_alpha, 0, sizeof(u_delay_alpha));
    memset(u_delay_beta, 0, sizeof(u_delay_beta));

    zero.sign = 1;
    rest_cnt = 0U;
    calib_res.status = CALIB_STATUS_RUNNING;
    calib_motor = m;
    /* 先将电机状态置为 CALIB 夺取功率级控制权，再经内存屏障公布 stage 启动 20 kHz 状态机 */
    m->state = MOTOR_STATE_CALIB;
    FOC_DMB();
    stage = CALIB_STAGE_ZERO;
    FOC_CritExit(irq);
    return true;
}

/**
  * @brief 中止当前辨识流程（立即关管，保留外部已锁存的 FAULT 状态）
  */
void Calib_Abort(void)
{
    uint32_t irq = FOC_CritEnter();
    if (stage != CALIB_STAGE_IDLE)
    {
        Calib_Fail();
    }
    FOC_CritExit(irq);
}

/**
  * @brief 查询辨识是否正在运行
  * @retval true 运行中（含等待主循环回写阶段）；false 空闲
  */
bool Calib_IsRunning(void)
{
    return (stage != CALIB_STAGE_IDLE);
}

/**
  * @brief 主循环调度：完成末阶段参数回写与 PI 重算，并执行慢速过温/编码器监测
  * @param m 电机句柄
  * @note 在主循环而非 20 kHz 中断中调用 Motor_UpdateCurrentPI()，既免去中断内 4 次 expf() 开销，
  *       又保证电机参数与电流环 PI 增益成对生效。
  */
void Calib_Process(Motor_t *m)
{
    if (m == NULL || stage == CALIB_STAGE_IDLE || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    /* 1. 末阶段收尾：四项实测均通过后，由主循环统一回写参数并重算离散 Z 域电流环 PI */
    if (stage == CALIB_STAGE_APPLY_PI)
    {
        m->encoder_sign = calib_res.encoder_sign;
        m->elec_zero = calib_res.elec_zero;
        m->rs = calib_res.rs;
        m->ld = calib_res.ld;
        m->lq = calib_res.lq;
        Motor_UpdateCurrentPI(m);

        /* 临界区内确认未被外部故障抢占，随后退出 CALIB 态并置成功标志 */
        uint32_t irq = FOC_CritEnter();
        if (stage == CALIB_STAGE_APPLY_PI && m->state == MOTOR_STATE_CALIB)
        {
            m->state = MOTOR_STATE_IDLE;
            calib_motor = NULL;
            calib_res.status = CALIB_STATUS_OK;
            stage = CALIB_STAGE_IDLE;
        }
        FOC_CritExit(irq);
        return;
    }

    /* 2. 辨识运行期间持续监测 MOS 温度与编码器心跳，任一异常立即中止 */
    m->temp_c = Bsp_ADC_GetTempC();
    if (!(m->temp_c <= PROTECT_TEMP_MAX_C) || !Bsp_Encoder_IsOnline(PROTECT_ENC_TIMEOUT_MS))
    {
        Calib_Abort();
    }
}

/**
  * @brief 20 kHz 辨识状态机节拍（由快环中断在 MOTOR_STATE_CALIB 态下调用）
  * @param m 电机句柄
  */
void Calib_FastTick_20kHz(Motor_t *m)
{
    CalibStage_t cur = stage;
    /* 空闲态或等待主循环收尾（APPLY_PI）期间不再驱动功率级 */
    if (cur == CALIB_STAGE_IDLE || cur == CALIB_STAGE_APPLY_PI || m->state != MOTOR_STATE_CALIB)
    {
        return;
    }

    /* 1. 采样三相电流、母线电压与原始机械角，并执行辨识专用软过流与母线窗保护 */
    Bsp_ADC_GetCurrent(&m->ia, &m->ib, &m->ic);
    m->vbus = Bsp_ADC_GetVbus();
    float raw_angle = Bsp_Encoder_GetAngleRad();

    if (!(fabsf(m->ia) <= CALIB_CURR_LIMIT_A &&
          fabsf(m->ib) <= CALIB_CURR_LIMIT_A &&
          fabsf(m->ic) <= CALIB_CURR_LIMIT_A) ||
        !(m->vbus >= PROTECT_VBUS_MIN_V && m->vbus <= PROTECT_VBUS_MAX_V))
    {
        Calib_Abort();
        return;
    }

    /* 2. Clarke 变换与机械角方向统一（ZERO 阶段方向未知用原角，后续阶段乘入已辨识的 encoder_sign） */
    float i_alpha = 0.0f;
    float i_beta = 0.0f;
    FOC_Clarke(m->ia, m->ib, &i_alpha, &i_beta);

    float mech = (cur != CALIB_STAGE_ZERO)
                 ? FOC_WrapAngle((float)calib_res.encoder_sign * raw_angle)
                 : raw_angle;
    float u_alpha = 0.0f;
    float u_beta = 0.0f;
    CalibTick_t ret = CALIB_TICK_RUN;
    m->mech_angle = mech;

    /* 3. 相邻实验间插入 0 V 休止窗，待绕组电流归零后再初始化并进入下一项实验 */
    if (rest_cnt > 0U)
    {
        if (--rest_cnt == 0U)
        {
            if (cur == CALIB_STAGE_RS)
            {
                memset(&rs, 0, sizeof(rs));
                rs.start_mech = mech; /* 锁存起始机械角，用于 Rs 阶段防误转监测 */
            }
            else
            {
                memset(&ls, 0, sizeof(ls));
                ls.is_d = (cur == CALIB_STAGE_LD);
                ls.start_mech = mech; /* 锁存起始机械角，用于 Ld/Lq 阶段防误转监测 */
                /* 锁存当前电角度正余弦，将高频方波严格注入固定 d 轴或 q 轴 */
                float th_e = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * mech - calib_res.elec_zero);
                FOC_SinCos(th_e, &ls.lock_s, &ls.lock_c);
            }
        }
    }
    else if (cur == CALIB_STAGE_ZERO)
    {
        ret = Calib_RunZero(raw_angle, i_alpha, i_beta, &u_alpha, &u_beta);
    }
    else if (cur == CALIB_STAGE_RS)
    {
        /* 谷点装载 + 下降沿采样对应约 1.45T 有效电压延时，以 0.45*u[k-2] + 0.55*u[k-1] 对齐当前采样电流 */
        float u_app_alpha = 0.45f * u_delay_alpha[0] + 0.55f * u_delay_alpha[1];
        ret = Calib_RunRs(mech, i_alpha, u_app_alpha, &u_alpha);
    }
    else
    {
        /* 同理重构两轴有效电压，消除 PWM-to-ADC 纯延时对复阻抗相位角的影响 */
        float u_app_alpha = 0.45f * u_delay_alpha[0] + 0.55f * u_delay_alpha[1];
        float u_app_beta = 0.45f * u_delay_beta[0] + 0.55f * u_delay_beta[1];
        ret = Calib_RunLs(mech, i_alpha, i_beta, u_app_alpha, u_app_beta, &u_alpha, &u_beta);
    }

    /* 4. SVPWM 调制并在短临界区内原子提交（复核 stage 与 state，防止覆盖本拍中途触发的硬件故障） */
    float da = 0.5f;
    float db = 0.5f;
    float dc = 0.5f;
    (void)FOC_SVPWM(u_alpha, u_beta, m->vbus, BSP_PWM_DUTY_MAX - 0.5f, &da, &db, &dc);

    uint32_t irq = FOC_CritEnter();
    if (stage == cur && m->state == MOTOR_STATE_CALIB)
    {
        if (ret == CALIB_TICK_FAIL)
        {
            Calib_Fail();
        }
        else if (ret == CALIB_TICK_DONE && cur == CALIB_STAGE_LQ)
        {
            /* 全部硬件实验结束：立即关管，清理旧速度/位置基准，交由主循环 Calib_Process 回写 PI */
            Bsp_PWM_Disable();
            m->pos_inited = false;
            m->speed_rpm = 0.0f;
            stage = CALIB_STAGE_APPLY_PI;
        }
        else if (!Bsp_PWM_SetDuty(da, db, dc))
        {
            Calib_Fail();
        }
        else
        {
            /* 推入两拍电压移位寄存器，供后续拍重构 PWM 实际施加电压 */
            u_delay_alpha[0] = u_delay_alpha[1];
            u_delay_beta[0] = u_delay_beta[1];
            u_delay_alpha[1] = u_alpha;
            u_delay_beta[1] = u_beta;

            if (ret == CALIB_TICK_DONE)
            {
                /* 顺序切入下一阶段，并插入 0 V 休止倒计时 */
                stage = (CalibStage_t)((uint8_t)cur + 1U);
                rest_cnt = CALIB_REST_TICKS;
            }
        }
    }
    FOC_CritExit(irq);
}

/* 私有函数实现 */

/*
 * 实验 1：双向扫圈电零位与编码器方向辨识
 * 流程：90° 预拉破死点 -> 0° 预对准 -> 正转扫圈（判方向 + 复相量累计）
 *       -> 停顿消振 -> 反转扫圈（复相量累计 + 相干度校验 + 正反均分消摩擦滞后） -> 回 0° 稳态保持
 */
static CalibTick_t Calib_RunZero(float raw_angle, float i_alpha, float i_beta,
                                 float *u_alpha, float *u_beta)
{
    float theta = 0.0f;

    switch (zero.step)
    {
        case ZERO_PREPULL:
            /* 先拉向 90°（持续 0.2 s），防止转子初始恰好停在 180° 不稳定平衡死点上拉不动 */
            theta = FOC_HALF_PI;
            if (++zero.tick >= 4000U)
            {
                zero.tick = 0U;
                zero.step = ZERO_ALIGN;
            }
            break;

        case ZERO_ALIGN:
            /* 拉回 0° 保持 0.4 s 待机械振荡平息，再锁存正转起点角度 start_raw */
            if (++zero.tick >= 8000U)
            {
                zero.start_raw = raw_angle;
                zero.tick = 0U;
                zero.step = ZERO_FWD;
            }
            break;

        case ZERO_FWD:
            /* 匀速正向旋转合成磁场，带动转子同步跟随 */
            theta = FOC_WrapAngle(FOC_TWO_PI * ((float)zero.tick / (float)ZERO_CYC_TICKS));

            /* 转过 1/4 电周期时检测机械角位移：位移过小判堵转/断线，方向符号确定 encoder_sign */
            if (zero.tick == (ZERO_CYC_TICKS / 4U))
            {
                float d_angle = FOC_WrapPi(raw_angle - zero.start_raw);
                if (fabsf(d_angle) < 0.03f)
                {
                    return CALIB_TICK_FAIL;
                }
                zero.sign = (d_angle > 0.0f) ? 1 : -1;
            }

            /* 跳过第 1 个电周期（启动瞬态），随后逐拍累计单位复相量 (cos(diff), sin(diff)) 避免 0/2π 跳变 */
            if (zero.tick >= ZERO_CYC_TICKS)
            {
                float diff = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * FOC_WrapAngle((float)zero.sign * raw_angle) - theta);
                float ds = 0.0f;
                float dc = 0.0f;
                FOC_SinCos(diff, &ds, &dc);
                zero.fwd_cos += dc;
                zero.fwd_sin += ds;
            }
            if (++zero.tick >= ZERO_SWEEP_TICKS)
            {
                zero.tick = 0U;
                zero.step = ZERO_PAUSE;
            }
            break;

        case ZERO_PAUSE:
            /* 正转结束后原地停顿 0.2 s 消除惯性摆动，再开始反转扫圈 */
            if (++zero.tick >= 4000U)
            {
                zero.tick = 0U;
                zero.step = ZERO_BWD;
            }
            break;

        case ZERO_BWD:
            /* 对称反转扫圈，同样跳过第 1 个电周期后累计反转复相量 */
            theta = FOC_WrapAngle(FOC_TWO_PI * ((float)(ZERO_SWEEP_TICKS - zero.tick) / (float)ZERO_CYC_TICKS));
            if (zero.tick >= ZERO_CYC_TICKS)
            {
                float diff = FOC_WrapAngle((float)MOTOR_POLE_PAIRS * FOC_WrapAngle((float)zero.sign * raw_angle) - theta);
                float ds = 0.0f;
                float dc = 0.0f;
                FOC_SinCos(diff, &ds, &dc);
                zero.bwd_cos += dc;
                zero.bwd_sin += ds;
            }
            if (++zero.tick >= ZERO_SWEEP_TICKS)
            {
                /*
                 * 复相量相干度校验：若极对数填错或中途卡转，diff 会随角度持续漂移导致矢量互相抵消，
                 * 合成能量 cos^2 + sin^2 远小于 (0.75 * N)^2，直接判失败以防写入错误零位。
                 */
                float min_norm = CALIB_STAGE_ZERO_MIN_COHERENCE * (float)(ZERO_SWEEP_TICKS - ZERO_CYC_TICKS);
                float min_energy = min_norm * min_norm;
                float fwd_energy = zero.fwd_cos * zero.fwd_cos + zero.fwd_sin * zero.fwd_sin;
                float bwd_energy = zero.bwd_cos * zero.bwd_cos + zero.bwd_sin * zero.bwd_sin;
                if (!(fwd_energy >= min_energy && bwd_energy >= min_energy))
                {
                    return CALIB_TICK_FAIL;
                }

                /* 正反转零位沿最短弧取中点，一阶抵消轴承摩擦滞后角与齿槽方向偏置 */
                float z_fwd = FOC_WrapAngle(atan2f(zero.fwd_sin, zero.fwd_cos));
                float z_bwd = FOC_WrapAngle(atan2f(zero.bwd_sin, zero.bwd_cos));
                calib_res.encoder_sign = zero.sign;
                calib_res.elec_zero = FOC_WrapAngle(z_bwd + 0.5f * FOC_WrapPi(z_fwd - z_bwd));
                zero.tick = 0U;
                zero.step = ZERO_HOLD;
            }
            break;

        default: /* ZERO_HOLD */
            /* 保持在 0° 处稳定 0.3 s，使转子停稳在 d 轴位置，紧接进入 Rs/Ld/Lq 静止实验 */
            if (++zero.tick >= 6000U)
            {
                return CALIB_TICK_DONE;
            }
            break;
    }

    /* 虚拟激励坐标系下的纯积分恒流调节：无需预先知道 Rs 即可稳定维持对齐电流 ZERO_CURR_A */
    float s = 0.0f;
    float c = 0.0f;
    float id = 0.0f;
    float iq = 0.0f;
    FOC_SinCos(theta, &s, &c);
    FOC_Park(i_alpha, i_beta, s, c, &id, &iq);

    /* 预拉前 0.1 s 斜坡升流，避免大电流阶跃冲击转子 */
    float tgt_i = (zero.step == ZERO_PREPULL)
                  ? (ZERO_CURR_A * fminf(1.0f, (float)zero.tick / 2000.0f))
                  : ZERO_CURR_A;
    zero.v_out = FOC_Clamp(zero.v_out + (tgt_i - id) * 10.0f * BSP_FAST_LOOP_DT,
                           0.0f, ZERO_MAX_VOLT_V);
    /* 沿虚拟 d 轴方向输出电压矢量（uq = 0） */
    *u_alpha = zero.v_out * c;
    *u_beta = zero.v_out * s;
    return CALIB_TICK_RUN;
}

/*
 * 实验 2：双档直流差分相电阻辨识 Rs = (U2 - U1) / (I2 - I1)
 * 物理要点：单点 U/I 会混入逆变器死区压降与功率管导通压降；
 * 取高低两档稳态电流做差分，可一阶抵消近似常数的功率级非线性偏置压降。
 */
static CalibTick_t Calib_RunRs(float mech, float i_alpha, float u_app_alpha, float *u_alpha)
{
    /* 直流测阻期间转子应静止在 d 轴，若发生明显转动会引入反电势污染测量，直接中止 */
    if (fabsf(FOC_WrapPi(mech - rs.start_mech)) > CALIB_MAX_MOVE_RAD)
    {
        return CALIB_TICK_FAIL;
    }

    if (rs.step == RS_RAMP)
    {
        /* 以 2 V/s 缓慢爬升 α 轴直流电压，直至相电流达到当前档位目标值 I1 或 I2 */
        float tgt_i = (rs.level == 0U) ? RS_I1_A : RS_I2_A;
        if (i_alpha < tgt_i)
        {
            rs.v_cmd += 2.0f * BSP_FAST_LOOP_DT;
        }
        /* 电压超限或爬坡超过 2 s 仍未达标（如电机断线），判失败 */
        if (rs.v_cmd > RS_MAX_VOLT_V || ++rs.tick > 40000U)
        {
            return CALIB_TICK_FAIL;
        }
        if (i_alpha >= tgt_i)
        {
            rs.tick = 0U;
            rs.step = RS_WAIT;
        }
    }
    else if (rs.step == RS_WAIT)
    {
        /* 稳压静置 0.1 s（2000 拍），待 L/R 感性暂态完全衰减 */
        if (++rs.tick >= 2000U)
        {
            rs.tick = 0U;
            rs.sum_i = 0.0f;
            rs.sum_v = 0.0f;
            rs.step = RS_AVG;
        }
    }
    else /* RS_AVG */
    {
        /* 连续累加 512 拍电流与延时对齐电压求均值，压低 ADC 采样噪声 */
        rs.sum_i += i_alpha;
        rs.sum_v += u_app_alpha;
        if (++rs.tick >= 512U)
        {
            float i_avg = rs.sum_i / 512.0f;
            float v_avg = rs.sum_v / 512.0f;
            if (rs.level == 0U)
            {
                /* 记录低档基准 (I1, V1)，切往高档继续爬坡 */
                rs.i1 = i_avg;
                rs.v1 = v_avg;
                rs.level = 1U;
                rs.tick = 0U;
                rs.step = RS_RAMP;
            }
            else
            {
                /* 差分计算 Rs 并校验物理合理区间 [0.02, 5.0] Ω（正向区间取反防 NaN） */
                float di = i_avg - rs.i1;
                float rs_ohm = (di > 0.05f) ? ((v_avg - rs.v1) / di) : -1.0f;
                if (!(rs_ohm >= 0.02f && rs_ohm <= 5.0f))
                {
                    return CALIB_TICK_FAIL;
                }
                calib_res.rs = rs_ohm;
                return CALIB_TICK_DONE;
            }
        }
    }

    *u_alpha = rs.v_cmd;
    return CALIB_TICK_RUN;
}

/*
 * 实验 3：1 kHz 高频方波基波复阻抗 + ZOH 精确离散模型辨识 Ld / Lq
 * 物理要点：
 * 1. 仅向锁定 d 轴（测 Ld）或 q 轴（测 Lq）注入正负对称 1 kHz 方波，平均转矩为零不扰动转子；
 * 2. 单频点 DFT 提取 1 kHz 基波复电压 U 与复电流 I，求得基波电抗 X_ac = Im(U / I)；
 * 3. 采用 ZOH 精确离散阻抗反解 decay = exp(-Rs*Ts/L) = X_ac / (X_ac + Rs*sin(ω*Ts))，
 *    比连续近似 L = X/ω 彻底消除高频离散采样畸变。
 */
static CalibTick_t Calib_RunLs(float mech, float i_alpha, float i_beta,
                               float u_app_alpha, float u_app_beta,
                               float *u_alpha, float *u_beta)
{
    /* 注入期间监测转子静止度（尤其是 q 轴注入，若角度偏大说明产生净转矩，直接中止） */
    if (fabsf(FOC_WrapPi(mech - ls.start_mech)) > CALIB_MAX_MOVE_RAD)
    {
        return CALIB_TICK_FAIL;
    }

    /* 1. 将实测电流与延时对齐电压同时投影到锁定的转子 (d, q) 坐标系 */
    float id = 0.0f;
    float iq = 0.0f;
    float ud = 0.0f;
    float uq = 0.0f;
    FOC_Park(i_alpha, i_beta, ls.lock_s, ls.lock_c, &id, &iq);
    FOC_Park(u_app_alpha, u_app_beta, ls.lock_s, ls.lock_c, &ud, &uq);

    /* 2. 跳过启动预热拍后，做 1 kHz 单频点 DFT 相关性累加（e^{-jωk} = cos - j·sin） */
    if (ls.tick >= LS_WARM_TICKS)
    {
        float s = 0.0f;
        float c = 0.0f;
        FOC_SinCos(FOC_TWO_PI * (float)(ls.tick % LS_PERIOD) / (float)LS_PERIOD, &s, &c);
        float u = ls.is_d ? ud : uq;
        float i = ls.is_d ? id : iq;
        ls.u_re += u * c;
        ls.u_im -= u * s;
        ls.i_re += i * c;
        ls.i_im -= i * s;
    }

    /* 3. 生成周期 LS_PERIOD（20 拍 = 1 kHz）的对称方波激励；到达末拍时结算电感 */
    float u_sq = ((ls.tick % LS_PERIOD) < (LS_PERIOD / 2U)) ? LS_VOLT_V : -LS_VOLT_V;
    if (++ls.tick >= (LS_WARM_TICKS + LS_FIT_TICKS))
    {
        /* 检查基波响应电流能量，拦截绕组开路或激励无效 */
        float i_mag2 = ls.i_re * ls.i_re + ls.i_im * ls.i_im;
        if (!(i_mag2 >= 1.0f))
        {
            return CALIB_TICK_FAIL;
        }
        /* 基波复阻抗虚部 X_ac = Im(U / I) = (u_im * i_re - u_re * i_im) / |I|^2 */
        float x_ac = (ls.u_im * ls.i_re - ls.u_re * ls.i_im) / i_mag2;
        /* ZOH 离散衰减因子 decay = exp(-Rs*Ts/L) ∈ (0, 1) */
        float decay = x_ac / (x_ac + calib_res.rs * CALIB_LS_SIN_OMEGA_TS);
        if (!(decay > 0.0f && decay < 1.0f))
        {
            return CALIB_TICK_FAIL;
        }
        /* 反解电感 L = -Rs*Ts / ln(decay)，并校验合理物理范围 [5 µH, 20 mH] */
        float l_h = -calib_res.rs * BSP_FAST_LOOP_DT / logf(decay);
        if (!(l_h >= 5.0e-6f && l_h <= 20.0e-3f))
        {
            return CALIB_TICK_FAIL;
        }

        if (ls.is_d)
        {
            calib_res.ld = l_h;
        }
        else
        {
            calib_res.lq = l_h;
        }
        return CALIB_TICK_DONE;
    }

    /* 4. 将单轴方波激励经反 Park 变换回静止 (α, β) 坐标系输出 */
    FOC_InvPark(ls.is_d ? u_sq : 0.0f, ls.is_d ? 0.0f : u_sq,
                ls.lock_s, ls.lock_c, u_alpha, u_beta);
    return CALIB_TICK_RUN;
}

/*
 * 辨识失败统一收尾（必须在临界区内调用）：
 * 立即关断三相桥、记录失败所在阶段号，并保证绝不覆盖外部已经锁存的 MOTOR_STATE_FAULT。
 */
static void Calib_Fail(void)
{
    Bsp_PWM_Disable();
    calib_res.fail_phase = (uint8_t)stage;
    calib_res.status = CALIB_STATUS_ERR;
    if (calib_motor != NULL && calib_motor->state == MOTOR_STATE_CALIB)
    {
        calib_motor->state = MOTOR_STATE_IDLE;
    }
    calib_motor = NULL;
    FOC_DMB();
    stage = CALIB_STAGE_IDLE;
}
