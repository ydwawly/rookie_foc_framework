/**
  * @file comp_board.h
  * @brief 补偿插件内部协作接口（本板专属速度调优与公共线性淡入工具）
  */

#ifndef COMP_BOARD_H
#define COMP_BOARD_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "motor.h"

/* 线性淡入权重：x <= lo 返回 0，x >= hi 返回 1，天然防 lo == hi 除零 */
static inline float Comp_FadeWeight(float x, float lo, float hi)
{
    if (x <= lo)
    {
        return 0.0f;
    }
    if (x >= hi)
    {
        return 1.0f;
    }
    return (x - lo) / (hi - lo);
}

void CompBoard_Reset(void);
void CompBoard_SpeedIn(Motor_t *m);
void CompBoard_SpeedFF(Motor_t *m);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* COMP_BOARD_H */
