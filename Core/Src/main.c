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
#include "fdcan.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "common_defs.h"
#include "emc2303.h"
#include "pwm.h"
#include "sensors.h"
#include "sma_actuator.h"
#include "comm_protocol.h"
#include "esp_comm.h"      /* 추가 */
#include <stdio.h>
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
static volatile uint32_t s_ctrl_tick = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void adc_conv_done(const uint16_t *buf, uint8_t len)
{
    (void)len;
    Sensor_UpdateADC(buf);
}

static void ctrl_loop_tick(void)
{
    s_ctrl_tick++;   /* main loop에서 SMA_Update 트리거 용도 */
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_I2C4_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM15_Init();
  MX_USART3_UART_Init();
  MX_TIM5_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_TIM8_Init();
  /* USER CODE BEGIN 2 */

  LED1_OFF;
  LED2_OFF;  /* LED2: HardFault 진단 전용으로 예약 */

  /* ── BSP 초기화 ── */
  BSP_UART3_Init();
  HAL_NVIC_DisableIRQ(DMA1_Stream3_IRQn);  /* USART3 TX DMA 미사용 — spurious interrupt 방지 */
  printf("\r\n=== SOFTROBOT CTRL v3.1.3 BOOT ===\r\n");

  BSP_CAN_Init();

  {
      uint8_t fan_ic1_ok = (BSP_I2C_IsReady(EMC2303_ADDR_IC1) == HAL_OK);
      uint8_t fan_ic2_ok = (BSP_I2C_IsReady(EMC2303_ADDR_IC2) == HAL_OK);
      if (!fan_ic1_ok) { printf("WARN: EMC2303 IC1(0x2E) not found — fan ch0~2 disabled\r\n"); }
      if (!fan_ic2_ok) { printf("WARN: EMC2303 IC2(0x2C) not found — fan ch3~5 disabled\r\n"); }
      if (fan_ic1_ok || fan_ic2_ok) { Fans6_Init(EMC_PROFILE_POWER_GATING, 500U); }
      else { printf("WARN: EMC2303 both ICs absent — fan init skipped\r\n"); }
  }
  BSP_PWM_Init();

  /* ── 모듈 초기화 ── */
  Sensor_Init();
  SMA_Init(10U);   /* 제어 주기 10ms = 100Hz */

  Comm_Init();
  BSP_UART3_RegisterRxCallback(Comm_RxByteCallback);
  BSP_UART3_StartRx();

  /* ── ADC DMA 시작 ── */
  BSP_ADC_RegisterConvCallback(adc_conv_done);
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, NVIC_PRIO_ADC_DMA, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED) != HAL_OK)
      Error_Handler();
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)g_adc_buf, CTRL_CH) != HAL_OK)
      Error_Handler();

  /* ── 제어루프 시작 (마지막) ── */
  BSP_TIM_ControlLoop_RegisterCallback(ctrl_loop_tick);
  BSP_TIM_ControlLoop_Init();

  /* ── ESP SPI 초기화 ── */
#if (FEATURE_ESP_COMM == 1U)
  ESP_Comm_Init();
  HAL_NVIC_SetPriority(EXTI2_IRQn,     NVIC_PRIO_EXTI_ESP, 0U);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, NVIC_PRIO_EXTI_ESP, 0U);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  printf("ESP SPI comm initialized\r\n");
#endif

  LED1_ON;
  printf("=== SYSTEM READY ===\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ── 100Hz 제어루프 ── */
    if (s_ctrl_tick > 0U) {
        s_ctrl_tick = 0U;
        SMA_Update();
        /* [FUTURE] FEATURE_ROBOT_CTRL: RobotCtrl_Update() — 상위 통합 제어기 */
        /* [FUTURE] FEATURE_INTENT_RECOG: IntentRecog_Update() — IMU/변위/힘 기반 의도인식 ON/OFF */
    }

    /* ── 통신 처리 ── */
    Comm_ProcessCommands();
    Comm_Tick();
#if (FEATURE_ESP_COMM == 1U)
    ESP_Comm_Tick();
#endif

    /* ── CAN 프레임 처리 ── */
    BSP_CAN_Frame_t frame;
    while (BSP_CAN_Poll(&frame)) {
        Sensor_UpdateCAN(&frame);
        LED1_TOGGLE;
    }

    /* ── 센서 타임아웃 감시 ── */
    static uint32_t s_last_timeout_check = 0U;
    uint32_t now = HAL_GetTick();
    if (now - s_last_timeout_check >= 500U) {
        s_last_timeout_check = now;
        Sensor_CheckTimeout(500U);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 68;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 3;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 6144;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.PLL2.PLL2M = 2;
  PeriphClkInitStruct.PLL2.PLL2N = 16;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
int _write(int file, char *ptr, int len)
{
    (void)file;
    return BSP_UART3_Transmit((const uint8_t *)ptr, (uint16_t)len);
}
/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
#ifdef USE_FULL_ASSERT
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
