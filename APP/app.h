/**
  * @file  app.h
  * @brief 应用层总入口与 Live Watch 控制变量
  */

#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "motor.h"
#include <stdint.h>

typedef enum __attribute__((packed))
{
    APP_CMD_STOP = 0U, /*!< 停机（运行或辨识均立即停止） */
    APP_CMD_START = 1U, /*!< 按 cmd_mode 启动电机 */
    APP_CMD_CLEAR_FAULT = 2U, /*!< 清除故障锁存 */
    APP_CMD_CALIB_STATIC = 3U /*!< 启动静态参数辨识 */
} AppCmd_t;

extern Motor_t motor; /*!< 全局电机句柄 */
extern volatile AppCmd_t cmd_enable; /*!< 启停/清故障/辨识命令 */
extern volatile uint8_t cmd_mode; /*!< 控制模式 (CtrlMode_t: 0~3) */

void App_Init(void);
void App_Loop(void);
void App_OnFastLoop_20kHz(void);
void App_OnHwFault(void);
void App_OnAdcFault(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* APP_H */
