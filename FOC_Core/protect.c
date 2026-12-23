/**
  * @file protect.c
  * @brief 物理级保护模块实现（纯逻辑，不直接依赖 BSP 头文件，便于宿主机单元测试）
  * @note 所有边界判断均采用正向有效区间取反 !(x >= min && x <= max)，确保 NaN 必然触发保护
  */

/* Includes */
#include "protect.h"
#include "motor_config.h"
#include <math.h>

/* 私有常量与去抖计数器 */
#define PROTECT_OVERSPEED_DEBOUNCE_MS 15U /*!< 超速去抖次数（1 kHz 下即 15 ms，避开单点毛刺） */
#define PROTECT_STALL_DEBOUNCE_MS 3000U /*!< 闭环满流堵转持续上限（3000 ms = 3 s） */
#define PROTECT_STALL_SPEED_RPM 15.0f /*!< 判定为堵转静止的转速上限 (rpm) */
#define PROTECT_STALL_CURRENT_A (0.85f * MOTOR_MAX_CURRENT_A) /*!< 判定为堵转过载的电流矢量门槛 (A) */

static uint8_t vbus_err_cnt = 0U; /*!< 母线过欠压连续越界计数 (ms) */
static uint8_t temp_err_cnt = 0U; /*!< MOS 过温连续越界计数 (ms) */
static uint8_t overspeed_cnt = 0U; /*!< 超速连续越界计数 (ms) */
static uint16_t stall_cnt = 0U; /*!< 闭环满流堵转连续计数 (ms) */

/* 对外函数 */

/**
  * @brief 复位全部保护去抖计数（使能电机、停机或清故障时调用）
  */
void Protect_Reset(void)
{
    vbus_err_cnt = 0U;
    temp_err_cnt = 0U;
    overspeed_cnt = 0U;
    stall_cnt = 0U;
}

/**
  * @brief 20 kHz 快速软过流检查（任一相超限或 NaN 立即上报，不去抖）
  * @param ia A 相电流 (A)
  * @param ib B 相电流 (A)
  * @param ic C 相电流 (A)
  * @retval 故障位组合（FaultFlags_t）
  */
uint16_t Protect_CheckFast(float ia, float ib, float ic)
{
    /* 过流属于瞬态烧管风险，零去抖立即关断；正向区间取反同步拦截 NaN */
    if (!(ia >= -PROTECT_CURRENT_MAX_A && ia <= PROTECT_CURRENT_MAX_A &&
          ib >= -PROTECT_CURRENT_MAX_A && ib <= PROTECT_CURRENT_MAX_A &&
          ic >= -PROTECT_CURRENT_MAX_A && ic <= PROTECT_CURRENT_MAX_A))
    {
        return FAULT_OVERCURRENT;
    }
    return FAULT_NONE;
}

/**
  * @brief 1 kHz 慢速物理保护（母线、温度、编码器失联、超速与闭环堵转）
  * @param vbus 母线电压 (V)
  * @param temp_c MOS 温度 (℃)
  * @param enc_lost 编码器失联标志
  * @param speed_rpm 实测机械转速 (rpm)
  * @param id d 轴电流反馈 (A)
  * @param iq q 轴电流反馈 (A)
  * @param closed_loop 是否处于闭环模式（true 时启用堵转保护）
  * @retval 故障位组合（FaultFlags_t）
  */
uint16_t Protect_CheckSlow(float vbus, float temp_c, bool enc_lost,
                           float speed_rpm, float id, float iq, bool closed_loop)
{
    uint16_t fault = FAULT_NONE;

    /* 1. 母线过欠压保护（3 ms 去抖，滤除启停瞬间母线电容纹波） */
    if (!(vbus >= PROTECT_VBUS_MIN_V && vbus <= PROTECT_VBUS_MAX_V))
    {
        if (++vbus_err_cnt >= PROTECT_VBUS_DEBOUNCE_MS)
        {
            fault |= (vbus > PROTECT_VBUS_MAX_V) ? FAULT_OVERVOLT : FAULT_UNDERVOLT;
        }
    }
    else
    {
        vbus_err_cnt = 0U;
    }

    /* 2. MOS 过温保护（100 ms 去抖；下限 -273.15 ℃ 同步拦截传感器 NaN） */
    if (!(temp_c >= -273.15f && temp_c <= PROTECT_TEMP_MAX_C))
    {
        if (++temp_err_cnt >= PROTECT_TEMP_DEBOUNCE_MS)
        {
            fault |= FAULT_OVERTEMP;
        }
    }
    else
    {
        temp_err_cnt = 0U;
    }

    /* 3. 编码器失联保护（仅闭环模式传入有效标志，底层已做 5 ms 通信超时判定） */
    if (enc_lost)
    {
        fault |= FAULT_SENSOR_LOST;
    }

    /* 4. 超速飞车保护（15 ms 去抖，防止电零位或编码器方向配反时正反馈加速飞车） */
    if (!(speed_rpm >= -PROTECT_OVERSPEED_RPM && speed_rpm <= PROTECT_OVERSPEED_RPM))
    {
        if (++overspeed_cnt >= PROTECT_OVERSPEED_DEBOUNCE_MS)
        {
            fault |= FAULT_OVERSPEED;
        }
    }
    else
    {
        overspeed_cnt = 0U;
    }

    /* 5. 闭环满流死堵保护（持续 3 s 高电流且几乎不转，用幅值平方比较省掉 sqrtf） */
    if (closed_loop && fabsf(speed_rpm) < PROTECT_STALL_SPEED_RPM &&
        id * id + iq * iq >= PROTECT_STALL_CURRENT_A * PROTECT_STALL_CURRENT_A)
    {
        if (++stall_cnt >= PROTECT_STALL_DEBOUNCE_MS)
        {
            fault |= FAULT_STALL;
        }
    }
    else
    {
        stall_cnt = 0U;
    }

    return fault;
}
