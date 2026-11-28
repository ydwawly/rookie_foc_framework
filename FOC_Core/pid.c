//
// Created by Administrator on 2026/11/28.
//

#include "pid.h"
#include <stdbool.h>

static float Clamp(float x, float limit)
{
    if (x >  limit) return  limit;
    if (x < -limit) return -limit;
    return x;
}

void PID_Init(PID_t *pid, float kp, float ki, float out_limit)
{
    pid->kp        = kp;
    pid->ki        = ki;
    pid->out_limit = out_limit;
    pid->integral  = 0.0f;
    pid->output    = 0.0f;
}

void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->output   = 0.0f;
}

float PID_Step(PID_t *pid, float error, float dt)
{
    // 1. 先算候选输出，判断当前是否饱和
    float p_term  = pid->kp * error;
    float raw_out = p_term + pid->integral;

    // 2. 条件积分抗饱和：仅在未饱和，或误差方向能帮积分退饱和时才积分
    bool sat_high = (raw_out >=  pid->out_limit) && (error > 0.0f);
    bool sat_low  = (raw_out <= -pid->out_limit) && (error < 0.0f);
    if (!sat_high && !sat_low)
    {
        pid->integral = Clamp(pid->integral + pid->ki * error * dt, pid->out_limit);
    }

    // 3. 合成并限幅输出
    pid->output = Clamp(p_term + pid->integral, pid->out_limit);
    return pid->output;
}