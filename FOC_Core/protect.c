/**
  * @file protect.c
  * @brief 物理级保护模块实现（纯逻辑，不直接依赖 BSP 头文件）
  */

/* Includes ------------------------------------------------------------------*/
#include "protect.h"
#include "motor_config.h"
#include <math.h>

/* 私有变量 ------------------------------------------------------------------*/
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
  * @brief 1 kHz 慢速物理保护（母线 3 ms 去抖、温度 100 ms 去抖、闭环编码器失联）
  * @param vbus 母线电压 (V)
  * @param temp_c MOS 温度 (℃)
  * @param enc_lost 编码器失联标志
  * @retval 故障位组合（FaultFlags_t）
  */
uint16_t Protect_CheckSlow(float vbus, float temp_c, bool enc_lost)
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

    return fault;
}
