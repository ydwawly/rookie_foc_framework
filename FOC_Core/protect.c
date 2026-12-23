/**
  * @file protect.c
  * @brief 物理级保护模块实现（纯逻辑，不直接依赖 BSP 头文件）
  */

/* Includes ------------------------------------------------------------------*/
#include "protect.h"
#include "motor_config.h"
#include <math.h>

/* 私有变量 ------------------------------------------------------------------*/
#define PROTECT_OVERSPEED_DEBOUNCE_MS 15U
#define PROTECT_STALL_DEBOUNCE_MS 3000U
#define PROTECT_STALL_SPEED_RPM 15.0f
#define PROTECT_STALL_CURRENT_A (0.85f * MOTOR_MAX_CURRENT_A)

static uint8_t overspeed_cnt;
static uint16_t stall_cnt;
static uint8_t vbus_err_cnt = 0U;
static uint8_t temp_err_cnt = 0U;

/* 对外函数 ------------------------------------------------------------------*/

/**
  * @brief 复位保护去抖计数
  */
void Protect_Reset(void)
{
    vbus_err_cnt = 0U;
    temp_err_cnt = 0U;
    overspeed_cnt = 0U;
    stall_cnt = 0U;
}

/**
  * @brief 20 kHz 快速软过流检查（任相超限立即上报，不去抖）
  * @param ia A 相电流 (A)
  * @param ib B 相电流 (A)
  * @param ic C 相电流 (A)
  * @retval 故障位组合（FaultFlags_t）
  */
uint16_t Protect_CheckFast(float ia, float ib, float ic)
{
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

    if (enc_lost)
    {
        fault |= FAULT_SENSOR_LOST;
    }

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
