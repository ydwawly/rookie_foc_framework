/**
  * @file pid.c
  * @brief 通用条件积分抗饱和 PI 控制器实现
  */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include "foc_math.h"
#include <stdbool.h>

/* 对外函数 ------------------------------------------------------------------*/

/**
  * @brief 初始化 PI 参数并清零状态
  * @param pid PI 控制器句柄
  * @param kp 比例增益
  * @param ki 积分增益（纯 P 控制时置 0）
  * @param out_limit 对称输出限幅（非负）
  */
void PID_Init(PID_t *pid, float kp, float ki, float out_limit)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->out_limit = out_limit;
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
  * @brief 复位积分与输出状态（保留增益参数）
  * @param pid PI 控制器句柄
  */
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
  * @brief 单拍步进计算：条件积分抗饱和 + 对称输出限幅
  * @param pid PI 控制器句柄
  * @param error 本拍误差（目标 - 反馈）
  * @param dt 步长 (s)
  * @retval 本拍限幅后的输出
  */
float PID_Step(PID_t *pid, float error, float dt)
{
    float p_term = pid->kp * error;
    float raw_out = p_term + pid->integral;
    bool sat_hi = (raw_out >= pid->out_limit) && (error > 0.0f);
    bool sat_lo = (raw_out <= -pid->out_limit) && (error < 0.0f);

    /* 条件积分抗饱和：输出已顶到限幅且误差继续加深饱和时暂停积分 */
    if (!sat_hi && !sat_lo)
    {
        pid->integral = FOC_Clamp(pid->integral + pid->ki * error * dt,-pid->out_limit, pid->out_limit);
    }

    /* 合成输出并对称限幅 */
    pid->output = FOC_Clamp(p_term + pid->integral, -pid->out_limit, pid->out_limit);
    return pid->output;
}
