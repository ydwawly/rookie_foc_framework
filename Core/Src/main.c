/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
static volatile bool foc_ready = false; /*!< FOC 就绪标志：初始化完成后中断才允许进入电机控制 */

volatile uint8_t cmd_enable = 0; /*!< 上位机命令字：1=启动，0=停机，2=清故障，3~6=校准任务 */
volatile uint8_t cmd_mode = 2; /*!< 控制模式命令：0=开环，1=力矩，2=速度，3=位置 */

static uint32_t last_ui_ms = 0U; /*!< 上次 UI 处理时刻 (ms) */
static uint32_t last_vofa_ms = 0U; /*!< 上次 VOFA+ 发送时刻 (ms) */
static MotorState_t prev_state = MOTOR_STATE_IDLE; /*!< 上一轮电机状态，用于命令字自动复位 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC2_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
    /* 1. 初始化编码器片选与 PWM 定时器（驱动引脚仍关闭，安全） */
    Bsp_Encoder_Init();
    Bsp_PWM_Init();

    /* 2. 启动 1kHz TIM2（同时给 ADC2 常规组提供硬件触发） */
    HAL_TIM_Base_Start_IT(&htim2);

    /* 3. 启动 ADC2 并完成 512 点零电流偏置校准（依赖 TIM1_CH4 触发） */
    if (!Bsp_ADC_Init())
    {
        /* 校准失败点亮红灯（LED 低电平有效） */
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        Error_Handler();
    }

    /* 4. 硬件层自检通过，点亮绿灯 */
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);

    /* 等待母线电压稳定（防止刚上电电容未充饱） */
    HAL_Delay(20);

    /* 初始化 FOC 核心，设置保守的默认测试参数 */
    Motor_Init(&motor);
    motor.openloop_rpm = 30.0f; /*!< 开环默认 30 rpm */
    motor.openloop_uq = 0.50f; /*!< 开环默认 0.5V（0.18Ω 绕组下峰值电流约 2.7A，安全） */
    motor.target_iq = 0.0f; /*!< 电流环默认 0A（最安全的零力矩状态） */
    motor.target_vel = 60.0f; /*!< 速度模式默认 60 rpm */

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
      /* 校准离线解算（大计算量浮点运算在主循环执行） */
      Motor_ProcessCalibration(&motor);
      uint32_t now = HAL_GetTick();

      /* 1. 500Hz 非阻塞发送 VOFA+ 波形（每 2ms 一帧） */
      if ((now - last_vofa_ms) >= 2U)
      {
          last_vofa_ms = now;
          Debug_Vofa_Send(&motor);
      }

      /* 2. 100Hz 处理调试指令与 RGB LED 指示 */
      if ((now - last_ui_ms) >= 10U)
      {
          last_ui_ms = now;

          /* 快照当前状态：本轮 UI 判断统一口径，避免中途被中断改变 */
          MotorState_t cur_state = motor.state;

          /* 校准自然结束或运行中触发故障时，自动复位命令字，防止反复重入 */
          if (prev_state == MOTOR_STATE_CALIB && cur_state != MOTOR_STATE_CALIB)
          {
              cmd_enable = 0U;
          }
          if (prev_state == MOTOR_STATE_RUN && cur_state == MOTOR_STATE_FAULT)
          {
              cmd_enable = 0U;
          }

          /* 命令字分发：启动 / 停机 / 清故障 / 校准任务；
             next_prev_state 记录动作后的预期状态，防止下一轮误判"自然结束" */
          MotorState_t next_prev_state = cur_state;
          if (cmd_enable == 1U && cur_state == MOTOR_STATE_IDLE)
          {
              CtrlMode_t m = (cmd_mode <= 3U) ? (CtrlMode_t)cmd_mode : CTRL_MODE_SPEED;
              if (Motor_Enable(&motor, m))
              {
                  next_prev_state = MOTOR_STATE_RUN;
              }
              else
              {
                  cmd_enable = 0U;
              }
          }
          else if (cmd_enable == 0U &&
                   (cur_state == MOTOR_STATE_RUN || cur_state == MOTOR_STATE_CALIB))
          {
              Motor_Disable(&motor);
              next_prev_state = motor.state;
          }
          else if (cmd_enable == 2U && cur_state == MOTOR_STATE_FAULT)
          {
              Motor_ClearFault(&motor);
              cmd_enable = 0U;
              next_prev_state = motor.state;
          }
          else if (cmd_enable >= 3U && cmd_enable <= 6U && cur_state == MOTOR_STATE_IDLE)
          {
              /* 3=零位, 4=Rs/Ld/Lq, 5=磁链, 6=全部串行 */
              static const CalibTask_t k_tasks[] = { CALIB_ZERO, CALIB_RL, CALIB_FLUX, CALIB_ALL };
              if (Motor_StartCalib(&motor, k_tasks[cmd_enable - 3U]))
              {
                  next_prev_state = MOTOR_STATE_CALIB;
              }
              else
              {
                  cmd_enable = 0U;
              }
          }

          prev_state = next_prev_state;

          /* LED 指示（低电平点亮）：绿=空闲/校准，蓝=运行/校准，红=故障；快照保证三灯同帧一致 */
          MotorState_t led_state = motor.state;
          bool is_idle = (led_state == MOTOR_STATE_IDLE);
          bool is_run = (led_state == MOTOR_STATE_RUN);
          bool is_calib = (led_state == MOTOR_STATE_CALIB);
          bool is_fault = (led_state == MOTOR_STATE_FAULT);
          HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, (is_idle || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
          HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, (is_run || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
          HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, is_fault ? GPIO_PIN_RESET : GPIO_PIN_SET);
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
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
  * @brief  20kHz ADC 注入转换完成处理入口。
  * @retval None
  */
void App_OnAdcInjectedIRQ(void)
{
    /* 读取 ADC 注入组，保留上电零偏校准功能 */
    Bsp_ADC_OnInjectedIRQ();

    /* 初始化完成后才执行 FOC */
    if (foc_ready)
    {
        Motor_FastLoop_20kHz(&motor);
    }

    /* 非阻塞发起下一帧编码器读取 */
    Bsp_Encoder_TriggerRead();
}

/**
  * @brief  ADC2 注入组转换完成回调：保留 HAL 回调接口，转发到应用入口。
  * @param  hadc 触发回调的 ADC 句柄
  * @retval None
  */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC2)
    {
        App_OnAdcInjectedIRQ();
    }
}

/**
  * @brief  ADC 严重异常处理：关断功率级并停止系统。
  * @retval None
  * @note   当前采用复位后才能恢复的保守策略
  */
void App_OnAdcFatal(void)
{
    __disable_irq();

    Bsp_PWM_Disable();

    foc_ready = false;

    Error_Handler();
}

/**
  * @brief  ADC DMA 或 HAL 异常回调：ADC2 异常按致命故障处理。
  * @param  hadc 触发回调的 ADC 句柄
  * @retval None
  */
void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC2)
    {
        App_OnAdcFatal();
    }
}

/**
  * @brief  定时器溢出回调：TIM2 提供 1kHz FOC 慢环入口。
  * @param  htim 触发回调的定时器句柄
  * @retval None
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
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
