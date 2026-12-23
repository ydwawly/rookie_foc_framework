/**
  * @file app.c
  * @brief 应用层调度：初始化、500 Hz 波形上报、100 Hz 按键/命令与 20 kHz 中断转发
  */

/* Includes */
#include "app.h"
#include "motor_config.h"
#include "foc_port.h"
#include "bsp_adc.h"
#include "bsp_led.h"
#include "bsp_pwm.h"
#include "bsp_sys.h"
#include "key.h"
#include "vofa.h"
#if FOC_ENABLE_CALIB
#include "calib.h"
#endif /* FOC_ENABLE_CALIB */

/* 对外全局变量（供调试器 Live Watch 直接读写） */
Motor_t motor;
volatile AppCmd_t cmd_enable = APP_CMD_STOP;
volatile uint8_t cmd_mode = CTRL_MODE_OPENLOOP;

/* 私有变量 */
static volatile bool foc_ready = false; /*!< 20 kHz 快环中断闸门，初始化完成后才开放 */
static uint32_t last_vofa_ms = 0U; /*!< 500 Hz VOFA+ 节拍时刻 (ms) */
static uint32_t last_ui_ms = 0U; /*!< 100 Hz UI 节拍时刻 (ms) */

/* RGB 状态灯映射表：绿=待命，蓝=运行，红=故障，黄=辨识 */
static const uint16_t led_rgb[4][3] =
{
    [MOTOR_STATE_IDLE] = { 0U, 300U, 0U },
    [MOTOR_STATE_RUN] = { 0U, 0U, 300U },
    [MOTOR_STATE_FAULT] = { 500U, 0U, 0U },
    [MOTOR_STATE_CALIB] = { 300U, 300U, 0U }
};

/* 私有函数声明 */
static void App_UiTask_100Hz(void);

/* 对外函数 */

/**
  * @brief 应用层初始化：依次启动板级底座、按键组件与 FOC 核心，最后开放快环中断
  */
void App_Init(void)
{
    /* 1. 启动硬件底座并阻塞完成 2048 点 ADC 零偏校准，失败直接停机报红灯 */
    if (!Bsp_Init())
    {
        Bsp_Panic();
    }

    /* 2. 初始化板载按键（上电已按住时屏蔽松手误触发） */
    Mod_Key_Init();

    /* 3. 初始化 FOC 核心并填入新手开箱即用的安全默认目标 */
    Motor_Init(&motor);
    motor.openloop_rpm = 30.0f;
    motor.openloop_uq = 1.0f;
    motor.target_speed = 60.0f;

    /* 4. 内存屏障确保 motor 与外设状态全部写完后，再打开 20 kHz 中断闸门 */
    FOC_DMB();
    foc_ready = true;

    /* 5. 点亮待命绿灯并初始化非实时任务节拍基准 */
    Bsp_LED_SetRGB(0U, 300U, 0U);
    last_vofa_ms = Bsp_GetTickMs();
    last_ui_ms = last_vofa_ms;
}

/**
  * @brief 主循环非实时任务（由 main while(1) 持续调用）
  */
void App_Loop(void)
{
    /* 按键自带 10 ms 门控，放主循环外层避免与 100 Hz UI 任务发生双门控拍频错位 */
    Mod_Key_Poll();
#if FOC_ENABLE_CALIB
    /* 静态辨识的非实时保护监测与末段 PI 增益安全回写 */
    Calib_Process(&motor);
#endif /* FOC_ENABLE_CALIB */

    uint32_t now_ms = Bsp_GetTickMs();

    /* 500 Hz：在主循环更新 NTC 温度 logf() 缓存（避免占用 20 kHz 中断），并 DMA 上报 VOFA+ 波形 */
    if ((now_ms - last_vofa_ms) >= 2U)
    {
        last_vofa_ms = now_ms;
        Bsp_ADC_UpdateTempC();
        float ch[8] =
        {
            motor.speed_ref, motor.speed_rpm, motor.iq_ref, motor.iq,
            motor.id, motor.elec_angle, motor.vbus, motor.temp_c
        };
        (void)Mod_Vofa_Send(ch, 8U);
    }

    /* 100 Hz：统一响应板载按键与 Live Watch 命令，并刷新状态灯 */
    if ((now_ms - last_ui_ms) >= 10U)
    {
        last_ui_ms = now_ms;
        App_UiTask_100Hz();
    }
}

/**
  * @brief 20 kHz 快环入口（由 ADC1_2 注入完成中断调用）
  * @note 辨识态与普通运行态互斥共用该 20 kHz 节拍，保障功率级控制权唯一
  */
void App_OnFastLoop_20kHz(void)
{
    if (!foc_ready)
    {
        return;
    }

#if FOC_ENABLE_CALIB
    if (motor.state == MOTOR_STATE_CALIB)
    {
        Calib_FastTick_20kHz(&motor);
        return;
    }
#endif /* FOC_ENABLE_CALIB */

    Motor_FastLoop_20kHz(&motor);
}

/**
  * @brief 硬件过流/驱动故障入口（由 EXTI2 外部比较器跳闸中断调用）
  */
void App_OnHwFault(void)
{
    /* 无论是否正在辨识，硬件故障均以最高优先级中止流程并锁存 FAULT */
#if FOC_ENABLE_CALIB
    Calib_Abort();
#endif /* FOC_ENABLE_CALIB */
    Motor_Fault(&motor, FAULT_OVERCURRENT);
}

/**
  * @brief ADC 注入队列溢出故障入口（由 ADC1_2 错误中断调用）
  */
void App_OnAdcFault(void)
{
#if FOC_ENABLE_CALIB
    Calib_Abort();
#endif /* FOC_ENABLE_CALIB */
    Motor_Fault(&motor, FAULT_ADC_OVERRUN);
}

/* 私有函数实现 */

/* 100 Hz UI 任务：故障/辨识边沿撤回命令 -> 按键映射 -> 命令分发 -> 状态灯刷新 */
static void App_UiTask_100Hz(void)
{
    static MotorState_t prev_state = MOTOR_STATE_IDLE;
    MotorState_t cur = motor.state;

    /* 1. 故障沿或辨识结束沿：自动撤回 cmd_enable，防止清故障或辨识完后意外自启 */
    if ((prev_state == MOTOR_STATE_RUN && cur == MOTOR_STATE_FAULT) ||
        (prev_state == MOTOR_STATE_CALIB && cur != MOTOR_STATE_CALIB))
    {
        cmd_enable = APP_CMD_STOP;
    }

    /* 2. 按键映射：KEY1 短按启停/清故障、长按启辨识；KEY2 待命态短按切模式、长按急停 */
    KeyEvent_t k1 = Mod_Key_GetEvent(KEY_ID_1);
    KeyEvent_t k2 = Mod_Key_GetEvent(KEY_ID_2);

    if (k1 == KEY_EVENT_CLICK)
    {
        cmd_enable = (cur == MOTOR_STATE_IDLE) ? APP_CMD_START
                   : (cur == MOTOR_STATE_FAULT) ? APP_CMD_CLEAR_FAULT
                   : APP_CMD_STOP;
    }
    else if (k1 == KEY_EVENT_LONG_PRESS && cur == MOTOR_STATE_IDLE)
    {
        cmd_enable = APP_CMD_CALIB_STATIC;
    }

    /* 禁止运行中热切控制模式，必须在待命态切换后重新启动 */
    if (k2 == KEY_EVENT_CLICK && cur == MOTOR_STATE_IDLE)
    {
        cmd_mode = (uint8_t)((cmd_mode + 1U) % ((uint8_t)CTRL_MODE_POSITION + 1U));
    }
    else if (k2 == KEY_EVENT_LONG_PRESS)
    {
        cmd_enable = APP_CMD_STOP;
    }

    /* 3. 命令分发（按键与 Live Watch 共用同一状态转换路径） */
    switch (cmd_enable)
    {
        case APP_CMD_START:
            if (cur == MOTOR_STATE_IDLE && cmd_mode <= (uint8_t)CTRL_MODE_POSITION)
            {
                (void)Motor_Enable(&motor, (CtrlMode_t)cmd_mode);
            }
            /* 启动被安全条件拒绝时立即撤回命令，避免条件刚恢复就突然转动 */
            if (motor.state != MOTOR_STATE_RUN)
            {
                cmd_enable = APP_CMD_STOP;
            }
            break;

        case APP_CMD_CALIB_STATIC:
#if FOC_ENABLE_CALIB
            if (cur == MOTOR_STATE_IDLE)
            {
                (void)Calib_StartStatic(&motor);
            }
#endif /* FOC_ENABLE_CALIB */
            if (motor.state != MOTOR_STATE_CALIB)
            {
                cmd_enable = APP_CMD_STOP;
            }
            break;

        case APP_CMD_CLEAR_FAULT:
            (void)Motor_ClearFault(&motor);
            cmd_enable = APP_CMD_STOP;
            break;

        default:
#if FOC_ENABLE_CALIB
            if (Calib_IsRunning())
            {
                Calib_Abort();
            }
#endif /* FOC_ENABLE_CALIB */
            /* 仅在运行态或门极仍使能时执行关断，避免待命态每 10 ms 反复进临界区并清空预置目标 */
            if (cur == MOTOR_STATE_RUN || Bsp_PWM_IsEnabled())
            {
                Motor_Disable(&motor);
            }
            cmd_enable = APP_CMD_STOP;
            break;
    }

    /* 4. 按最终状态刷新 RGB 状态灯 */
    prev_state = motor.state;
    uint8_t idx = (prev_state <= MOTOR_STATE_CALIB) ? (uint8_t)prev_state : (uint8_t)MOTOR_STATE_FAULT;
    Bsp_LED_SetRGB(led_rgb[idx][0], led_rgb[idx][1], led_rgb[idx][2]);
}
