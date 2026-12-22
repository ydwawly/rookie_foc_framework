/**
  * @file pid.h
  * @brief 通用条件积分抗饱和 PI 控制器
  */

#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp; /*!< 比例增益 */
    float ki; /*!< 积分增益（纯 P 控制时置 0） */
    float out_limit; /*!< 对称输出限幅 [-out_limit, +out_limit] */
    float integral; /*!< 积分状态 */
    float output; /*!< 本拍输出 */
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float out_limit);
void PID_Reset(PID_t *pid);
float PID_Step(PID_t *pid, float error, float dt);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
