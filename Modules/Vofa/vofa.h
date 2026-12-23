/**
  * @file vofa.h
  * @brief VOFA+ JustFloat 浮点波形上报接口
  */

#ifndef VOFA_H
#define VOFA_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

#define VOFA_MAX_CH 16U /*!< 单帧最大浮点通道数 */

bool Mod_Vofa_Send(const float *ch, uint8_t count);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* VOFA_H */