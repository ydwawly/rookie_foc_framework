/**
  * @file pid.c
  * @brief 通用条件积分抗饱和 PI 控制器实现
  * @note 供电流环 (d/q)、速度环与位置环（ki = 0）共同复用
  */

/* Includes */
#include "pid.h"
#include "foc_math.h"
#include <stdbool.h>

/* 对外函数 */

/**
  * @brief 初始化 PI 增益、限幅并清零内部状态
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
  * @brief 复位积分与输出状态（保留当前增益与限幅参数）
  * @param pid PI 控制器句柄
  */
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
  * @brief 单拍步进计算：条件积分抗饱和（Clamping）+ 对称输出限幅
  * @param pid PI 控制器句柄
  * @param error 本拍误差（目标 - 反馈）
  * @param dt 步长 (s)
  * @retval 本拍限幅后的控制输出
  */
float PID_Step(PID_t *pid, float error, float dt)
{
    /* 1. 先按上拍积分预估未限幅输出，判断是否已顶到饱和边界 */
    float p_term = pid->kp * error;
    float raw_out = p_term + pid->integral;
    bool sat_hi = (raw_out >= pid->out_limit) && (error > 0.0f);
    bool sat_lo = (raw_out <= -pid->out_limit) && (error < 0.0f);

    /* 2. 条件积分抗饱和：仅在输出顶限且误差继续推向饱和时冻结积分；
          一旦误差反向（有助于退出饱和），立即允许退积分，避免响应迟滞与超调 */
    if (!sat_hi && !sat_lo)
    {
        /* 积分状态以物理输出单位保存：动态调整 ki 不会导致历史积分跳变，稳态（error=0）下改 kp/ki 亦无输出跳变 */
        pid->integral = FOC_Clamp(pid->integral + pid->ki * error * dt,
                                  -pid->out_limit, pid->out_limit);
    }

    /* 3. 合成 P + I 输出并做对称限幅 */
    pid->output = FOC_Clamp(p_term + pid->integral, -pid->out_limit, pid->out_limit);
    return pid->output;
}
