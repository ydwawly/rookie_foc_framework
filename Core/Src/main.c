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
Motor_t g_motor;
static volatile bool foc_ready = false;

volatile uint8_t cmd_enable = 0;   // 1=启动, 0=停机, 2=清故障
volatile uint8_t cmd_mode   = 2;   // 0=开环, 1=力矩, 2=速度, 3=位置

static uint32_t last_ui_ms   = 0U;
static uint32_t last_vofa_ms = 0U;
static MotorState_t prev_state   = MOTOR_STATE_IDLE;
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
    // 1. 初始化编码器片选与 PWM 定时器（驱动引脚仍关闭，安全）
    Bsp_Encoder_Init();
    Bsp_PWM_Init();
    // 2. 启动 1kHz TIM2（同时给 ADC2 常规组提供硬件触发）
    HAL_TIM_Base_Start_IT(&htim2);
    // 3. 启动 ADC2 并完成 512 点零电流偏置校准（依赖 TIM1_CH4 触发）
    if (!Bsp_ADC_Init())
    {
        // 校准失败点亮红灯（LED 低电平有效）
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        Error_Handler();
    }
    // 4. 硬件层自检通过，点亮绿灯
    HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, GPIO_PIN_RESET);
    // 等待母线电压稳定（防止刚上电电容未充饱）
    HAL_Delay(20);
    // 初始化 FOC 核心，设置保守的默认测试参数
    Motor_Init(&g_motor);
    g_motor.openloop_rpm = 30.0f;   // 开环默认 30 rpm
    g_motor.openloop_uq  = 0.50f;   // 开环默认 0.5V（0.18Ω 绕组下峰值电流约 2.7A，安全）
    g_motor.target_iq    = 0.0f;    // 电流环默认 0A（最安全的零力矩状态）
    g_motor.target_vel   = 60.0f;   // 速度模式默认 60 rpm
    foc_ready = true;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
      uint32_t now = HAL_GetTick();

      // 1. 500Hz 非阻塞发送 VOFA+ 波形（每 2ms 一帧）
      if ((now - last_vofa_ms) >= 2U)
      {
          last_vofa_ms = now;
          Debug_Vofa_Send(&g_motor);
      }
      // 2. 100Hz 处理调试指令与 RGB LED 指示
      if ((now - last_ui_ms) >= 10U)
      {
          last_ui_ms = now;

          // 校准自然结束或运行中触发故障时，自动复位命令字，防止反复重入
          if (prev_state == MOTOR_STATE_CALIB && g_motor.state != MOTOR_STATE_CALIB)
              cmd_enable = 0U;
          if (prev_state == MOTOR_STATE_RUN && g_motor.state == MOTOR_STATE_FAULT)
              cmd_enable = 0U;

          if (cmd_enable == 1U && g_motor.state == MOTOR_STATE_IDLE)
          {
              CtrlMode_t m = (cmd_mode <= 3U) ? (CtrlMode_t)cmd_mode : CTRL_MODE_SPEED;
              if (!Motor_Enable(&g_motor, m))
                  cmd_enable = 0U;
          }
          else if (cmd_enable == 0U &&
                   (g_motor.state == MOTOR_STATE_RUN || g_motor.state == MOTOR_STATE_CALIB))
          {
              Motor_Disable(&g_motor);
          }
          else if (cmd_enable == 2U && g_motor.state == MOTOR_STATE_FAULT)
          {
              Motor_ClearFault(&g_motor);
              cmd_enable = 0U;
          }
          else if (cmd_enable == 3U && g_motor.state == MOTOR_STATE_IDLE)
          {
              // 启动成功时保持 cmd_enable == 3，直到校准结束由上方 prev_state 自动清零
              if (!Motor_StartCalib(&g_motor))
                  cmd_enable = 0U;
          }

          prev_state = g_motor.state;

          bool is_idle  = (g_motor.state == MOTOR_STATE_IDLE);
          bool is_run   = (g_motor.state == MOTOR_STATE_RUN);
          bool is_calib = (g_motor.state == MOTOR_STATE_CALIB);
          bool is_fault = (g_motor.state == MOTOR_STATE_FAULT);
          HAL_GPIO_WritePin(LED_G_GPIO_Port, LED_G_Pin, (is_idle || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
          HAL_GPIO_WritePin(LED_B_GPIO_Port, LED_B_Pin, (is_run  || is_calib) ? GPIO_PIN_RESET : GPIO_PIN_SET);
          HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, is_fault              ? GPIO_PIN_RESET : GPIO_PIN_SET);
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
// 20kHz 注入完成回调（ADC2）
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC2) return;

    Bsp_ADC_OnInjectedIRQ();
    if (foc_ready)
        Motor_FastLoop_20kHz(&g_motor);

    Bsp_Encoder_TriggerRead();
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2 && foc_ready)
        Motor_SlowLoop_1kHz(&g_motor);
}

// SPI1 DMA 收发完成回调（磁编码器）
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI1)
        Bsp_Encoder_OnDmaComplete();
}

// SPI1 错误回调
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI1)
        Bsp_Encoder_OnError();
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
