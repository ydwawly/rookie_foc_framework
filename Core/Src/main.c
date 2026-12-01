/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * @note           : USART1、KEY1/KEY2、DRV_D_EN 为板载预留硬件外设，当前未使用。
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor_config.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_encoder.h"
#include "motor.h"
#include "debug_vofa.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/**
  * @brief 上位机/Live Watch 调试命令字（紧缩为 1 字节，与 SWD 自动化脚本完全兼容）
  */
typedef enum __attribute__((packed))
{
    APP_CMD_STOP = 0,        /*!< 0: 停机 */
    APP_CMD_START = 1,       /*!< 1: 按 cmd_mode 启动运行 */
    APP_CMD_CLEAR_FAULT = 2, /*!< 2: 清除故障锁存 */
    APP_CMD_CALIB_ZERO = 3,  /*!< 3: 电零位与方向校准 */
    APP_CMD_CALIB_RL = 4,    /*!< 4: 相电阻与电感辨识 */
    APP_CMD_CALIB_FLUX = 5,  /*!< 5: 永磁磁链辨识 */
    APP_CMD_CALIB_ALL = 6    /*!< 6: 一键全套串行校准 */
} AppCmd_t;

_Static_assert(sizeof(AppCmd_t) == 1U, "AppCmd_t must be 1 byte for SWD compatibility");
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
Motor_t motor; /*!< 全局电机对象 */
static volatile bool foc_ready = false; /*!< FOC 就绪标志：初始化完成后中断才允许进入控制 */

volatile AppCmd_t cmd_enable = APP_CMD_STOP; /*!< 调试命令字：见 AppCmd_t */
volatile uint8_t cmd_mode = CTRL_MODE_SPEED; /*!< 控制模式：0=开环，1=力矩，2=速度，3=位置，4=真无感 */

static uint32_t last_ui_ms = 0U; /*!< 上次 UI 处理时刻 (ms) */
static uint32_t last_vofa_ms = 0U; /*!< 上次 VOFA+ 发送时刻 (ms) */
static MotorState_t prev_state = MOTOR_STATE_IDLE; /*!< 上一轮状态，用于命令字自动复位 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_PollUi_100Hz(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC2_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
    /* 1. 初始化编码器片选与 PWM 定时器（驱动使能引脚仍关闭，安全） */
    Bsp_Encoder_Init();
    Bsp_PWM_Init();

    /* 2. 启动 1kHz TIM2（同时给 ADC2 常规组提供硬件触发） */
    HAL_TIM_Base_Start_IT(&htim2);

    /* 3. 等待母线稳定后启动 ADC2，完成 2048 点零电流偏置校准 */
    HAL_Delay(20);
    if (!Bsp_ADC_Init())
    {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        Error_Handler();
    }

    /* 4. 硬件自检通过，点亮绿灯 */
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);

    /* 5. 初始化 FOC 核心并设置保守的默认测试参数 */
    Motor_Init(&motor);
    motor.openloop_rpm = 30.0f; /*!< 开环默认 30 rpm */
    motor.openloop_uq = 0.50f;  /*!< 开环默认 0.5V，安全限流 */
    motor.target_iq = 0.0f;     /*!< 电流环默认 0A */
    motor.target_vel = 60.0f;   /*!< 速度模式默认 60 rpm */

    /* 内存屏障：确保参数初始化先于 foc_ready 对中断可见 */
    __DMB();
    foc_ready = true;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
      /* 1. 校准离线解算（大计算量浮点运算在主循环执行） */
      Motor_ProcessCalibration(&motor);

      uint32_t now = HAL_GetTick();

      /* 2. 500Hz 非阻塞发送 VOFA+ 波形 */
      if ((now - last_vofa_ms) >= 2U)
      {
          last_vofa_ms = now;
          Debug_Vofa_Send(&motor);
      }

      /* 3. 100Hz 轮询调试命令字并刷新 RGB 状态灯 */
      if ((now - last_ui_ms) >= 10U)
      {
          last_ui_ms = now;
          App_PollUi_100Hz();
      }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  100Hz 处理上位机调试命令字并更新 RGB 状态指示灯。
  */
static void App_PollUi_100Hz(void)
{
    MotorState_t cur_state = motor.state;

    /* 校准自然结束或运行中触发故障时，自动复位命令字，防止反复重入 */
    if ((prev_state == MOTOR_STATE_CALIB && cur_state != MOTOR_STATE_CALIB) || (prev_state == MOTOR_STATE_RUN && cur_state == MOTOR_STATE_FAULT))
    {
        cmd_enable = APP_CMD_STOP;
    }

    AppCmd_t cmd = cmd_enable; /* 本轮统一快照，防止 SWD 并发改写导致跨分支或数组下标撕裂 */

    MotorState_t next_prev_state = cur_state;
    if (cmd == APP_CMD_START && cur_state == MOTOR_STATE_IDLE)
    {
        CtrlMode_t m = (cmd_mode <= (uint8_t)CTRL_MODE_SENSORLESS) ? (CtrlMode_t)cmd_mode : CTRL_MODE_SPEED;
        if (Motor_Enable(&motor, m))
        {
            next_prev_state = MOTOR_STATE_RUN;
        }
        else
        {
            cmd_enable = APP_CMD_STOP;
        }
    }
    else if (cmd == APP_CMD_STOP && (cur_state == MOTOR_STATE_RUN || cur_state == MOTOR_STATE_CALIB))
    {
        Motor_Disable(&motor);
        next_prev_state = motor.state;
    }
    else if (cmd == APP_CMD_CLEAR_FAULT && cur_state == MOTOR_STATE_FAULT)
    {
        Motor_ClearFault(&motor);
        cmd_enable = APP_CMD_STOP;
        next_prev_state = motor.state;
    }
    else if (cmd >= APP_CMD_CALIB_ZERO && cmd <= APP_CMD_CALIB_ALL && cur_state == MOTOR_STATE_IDLE)
    {
        static const CalibTask_t k_tasks[] = { CALIB_ZERO, CALIB_RL, CALIB_FLUX, CALIB_ALL };
        if (Motor_StartCalib(&motor, k_tasks[(uint8_t)cmd - (uint8_t)APP_CMD_CALIB_ZERO]))
        {
            next_prev_state = MOTOR_STATE_CALIB;
        }
        else
        {
            cmd_enable = APP_CMD_STOP;
        }
    }

    prev_state = next_prev_state;

    /* LED 指示（低电平点亮）：绿=空闲/校准，蓝=运行/校准，红=故障 */
    MotorState_t led_state = motor.state;
    bool is_idle  = (led_state == MOTOR_STATE_IDLE);
    bool is_run   = (led_state == MOTOR_STATE_RUN);
    bool is_calib = (led_state == MOTOR_STATE_CALIB);
    bool is_fault = (led_state == MOTOR_STATE_FAULT);
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, (is_idle || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, (is_run || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, is_fault ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/**
  * @brief  20kHz ADC 注入转换完成入口（由 stm32g4xx_it.c 的 ADC1_2_IRQHandler 直接调用）。
  */
void App_OnAdcInjectedIRQ(void)
{
    Bsp_ADC_OnInjectedIRQ();

    if (foc_ready)
    {
        Motor_FastLoop_20kHz(&motor);
    }

    Bsp_Encoder_TriggerRead();
}

/**
  * @brief  ADC 严重异常处理：关断功率级并停机（保守策略，需复位恢复）。
  */
void App_OnAdcFatal(void)
{
    __disable_irq();
    Bsp_PWM_Disable();
    foc_ready = false;
    Error_Handler();
}

/**
  * @brief  ADC DMA 异常回调（DMA1_Channel1 错误中断经 HAL_DMA_IRQHandler 触发）。
  */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC2)
    {
        App_OnAdcFatal();
    }
}

/**
  * @brief  TIM2 1kHz 溢出回调：FOC 慢环入口。
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2 && foc_ready)
    {
        Motor_SlowLoop_1kHz(&motor);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */