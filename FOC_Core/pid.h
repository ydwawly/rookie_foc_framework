//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_PID_H
#define ROOKIE_FOC_FRAMEWORK_PID_H

typedef struct {
    float kp;         // 比例系数
    float ki;         // 积分系数（纯 P 控制如位置环时置 0）
    float out_limit;  // 对称输出限幅 [-out_limit, +out_limit]

    float integral;   // 积分状态
    float output;     // 本周期最终输出
} PID_t;

void  PID_Init(PID_t *pid, float kp, float ki, float out_limit);
void  PID_Reset(PID_t *pid);
float PID_Step(PID_t *pid, float error, float dt);


#endif //ROOKIE_FOC_FRAMEWORK_PID_H