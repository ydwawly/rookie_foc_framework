/**
  * @file comp.h
  * @brief FOC 进阶补偿插件对外接口（5 个标准插槽接入 motor.c）
  */

#ifndef COMP_H
#define COMP_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "motor.h"

void Comp_Reset(void);
void Comp_Voltage(Motor_t *m);
void Comp_Duty(Motor_t *m, float sin_t, float cos_t);
void Comp_SpeedIn(Motor_t *m);
void Comp_SpeedOut(Motor_t *m);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_H */
