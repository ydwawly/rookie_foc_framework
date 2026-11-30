/**
  ******************************************************************************
  * @file    motor_calib.h
  * @brief   校准任务串行调度器对外接口。
  *          统一管理零位 / RL / 磁链三类校准的启动、中止、分发与阶段切换：
  *           + 单步任务启动与一键全套（ZERO → RL → FLUX）串行执行
  *           + 20kHz 中断分发：开环电压注入型 / 闭环型校准
  *           + 1kHz 慢环：闭环型校准速度环
  *           + 主循环：离线解算与全流程阶段切换
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_MOTOR_CALIB_H
#define ROOKIE_FOC_FRAMEWORK_MOTOR_CALIB_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/
/* 全流程校准时，相邻两个实验阶段间的零电压休止时长（20kHz 时钟：2000tick = 100ms）。
   作用：让上一阶段的残余电流完全衰减、转子稳定，避免前后实验互相干扰 */
#define CALIB_SEQ_PAUSE_TICKS 2000U

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 串行调度器内部状态
  */
typedef enum
{
    MSEQ_IDLE = 0, /*!< 空闲状态，无校准任务运行 */
    MSEQ_RUN, /*!< 当前子校准任务运行中 */
    MSEQ_WAIT_NEXT, /*!< 等待进入下一阶段：零电压休止中 */
    MSEQ_ABORT_REQ /*!< 中止请求：等待中断侧处理收尾 */
} SeqState_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup MOTOR_CALIB_Exported_Functions 校准调度器对外接口
  * @brief    函数详细说明见 motor_calib.c 定义处
  * @{
  */
bool MotorCalib_Start(Motor_t *m, CalibTask_t task);
void MotorCalib_Abort(Motor_t *m);
bool MotorCalib_UsesClosedLoop(void);
bool MotorCalib_FastVoltageTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta);
bool MotorCalib_FastPreTick(Motor_t *m);
void MotorCalib_FastPostTick(Motor_t *m, float sin_t, float cos_t);
void MotorCalib_SlowLoop(Motor_t *m);
void MotorCalib_Process(Motor_t *m);
CalibStatus_t MotorCalib_GetStatus(void);
CalibTask_t MotorCalib_GetActiveTask(void);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_MOTOR_CALIB_H */