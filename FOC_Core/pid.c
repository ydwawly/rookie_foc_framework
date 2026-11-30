/**
  ******************************************************************************
  * @file    pid.c
  * @brief   通用 PI 控制器实现。
  *          采用条件积分抗饱和策略：输出饱和且误差会加深饱和时暂停积分，
  *          避免积分项无限累积导致退饱和迟滞。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "pid.h"
#include <stdbool.h>

/* Private function prototypes -----------------------------------------------*/
static float Clamp(float x, float limit);

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  对称钳位：将 x 限制在 [-limit, +limit] 区间内。
  * @param  x 输入值
  * @param  limit 对称限幅值（正数）
  * @retval 钳位后的值
  */
static float Clamp(float x, float limit)
{
    if (x > limit)
    {
        return limit;
    }
    if (x < -limit)
    {
        return -limit;
    }
    return x;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化 PI 控制器：写入增益与限幅，清零积分和输出状态。
  * @param  pid 控制器实例指针
  * @param  kp 比例系数
  * @param  ki 积分系数（纯 P 控制时置 0）
  * @param  out_limit 对称输出限幅值
  * @retval None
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
  * @brief  复位控制器状态：清零积分与输出，保留增益参数。
  * @param  pid 控制器实例指针
  * @retval None
  */
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->output = 0.0f;
}

/**
  * @brief  单步 PI 计算：比例项 + 条件积分 + 输出限幅。
  * @param  pid 控制器实例指针
  * @param  error 本周期误差（目标值 - 反馈值）
  * @param  dt 计算周期 (s)
  * @retval 本周期控制器输出（已限幅）
  */
float PID_Step(PID_t *pid, float error, float dt)
{
    /* 1. 先算候选输出，判断当前是否饱和 */
    float p_term = pid->kp * error;
    float raw_out = p_term + pid->integral;

    /* 2. 条件积分抗饱和：仅在未饱和，或误差方向能帮积分退饱和时才积分 */
    bool sat_high = (raw_out >= pid->out_limit) && (error > 0.0f);
    bool sat_low = (raw_out <= -pid->out_limit) && (error < 0.0f);
    if (!sat_high && !sat_low)
    {
        pid->integral = Clamp(pid->integral + pid->ki * error * dt, pid->out_limit);
    }

    /* 3. 合成并限幅输出 */
    pid->output = Clamp(p_term + pid->integral, pid->out_limit);

    return pid->output;
}