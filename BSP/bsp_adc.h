/**
  * @file  bsp_adc.h
  * @brief 双 ADC 同步采样驱动（20 kHz 三相电流与母线电压，1 kHz MOS 温度与电位器）
  */

#ifndef BSP_ADC_H
#define BSP_ADC_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>

bool Bsp_ADC_Init(void);
void Bsp_ADC_OnInjectedIRQ(void);
void Bsp_ADC_GetCurrent(float *ia_a, float *ib_a, float *ic_a);
float Bsp_ADC_GetVbus(void);
void Bsp_ADC_UpdateTempC(void);
float Bsp_ADC_GetTempC(void);
float Bsp_ADC_GetAuxNorm(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_ADC_H */
