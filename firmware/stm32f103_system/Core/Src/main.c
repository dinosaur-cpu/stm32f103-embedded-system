/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F103RB Multi-Peripheral Real-Time Control System
  ******************************************************************************
  */
/* USER CODE END Header */
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN PV */
volatile uint16_t adc_dma_buf[2] = {0, 0};   // [0]: PA0 (CH0), [1]: PA1 (CH1)
volatile uint8_t  adc_sample_ready = 0;      // 1 kHz 샘플링 완료 플래그
volatile uint8_t  system_mode = 0;           // 0: ADC 가변 듀티, 1: 고정 50% 듀티
volatile uint32_t last_btn_tick = 0;         // EXTI0(PB0) 디바운싱 타임스탬프
/* USER CODE END PV */

void SystemClock_Config(void);

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  MX_IWDG_Init();

  /* USER CODE BEGIN 2 */
  char tx_buf[96];
  uint32_t last_uart_tick = 0;

  HAL_ADCEx_Calibration_Start(&hadc1);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, 2);

  // [수정 1] 64MHz 기준(ARR=3199)의 50% 초기 듀티: 1800 -> 1600
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 1600);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_Base_Start(&htim3);

  // [수정 2] 부팅 메시지 클럭 표기 수정 (72MHz -> 64MHz)
  const char *boot_msg = "\r\n[BOOT] STM32F103RB 64MHz System Ready\r\n";
  HAL_UART_Transmit(&huart2, (uint8_t *)boot_msg, strlen(boot_msg), 100);
  /* USER CODE END 2 */

  while (1)
  {
    /* USER CODE BEGIN 3 */
    if (adc_sample_ready)
    {
      adc_sample_ready = 0;
      uint16_t ch0 = adc_dma_buf[0];
      // [수정 3] 64MHz 기준 최대 ARR(3199) 및 50% 듀티(1600) 적용
      uint16_t pwm_ccr = (system_mode == 0)
                         ? (uint16_t)(((uint32_t)ch0 * 3199U) / 4095U)
                         : 1600U;
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm_ccr);
    }

    if ((HAL_GetTick() - last_uart_tick) >= 200U)
    {
      last_uart_tick = HAL_GetTick();
      uint16_t ch0 = adc_dma_buf[0];
      uint16_t ch1 = adc_dma_buf[1];
      // [수정 4] 듀티 백분율 계산 분모 수정 (3599U -> 3199U)
      uint32_t duty_pct = (__HAL_TIM_GET_COMPARE(&htim1, TIM_CHANNEL_1) * 100U) / 3199U;

      int len = snprintf(tx_buf, sizeof(tx_buf),
                         "MODE:%u | CH0:%4u | CH1:%4u | PWM_DUTY:%3lu%%\r\n",
                         system_mode, ch0, ch1, duty_pct);
      if (len > 0)
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)tx_buf, (uint16_t)len, 50);
      }
    }

    HAL_IWDG_Refresh(&hiwdg);
    /* USER CODE END 3 */
  }
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    adc_sample_ready = 1;
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1);
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  // PB0 (GPIO_EXTI0) 버튼 입력 처리
  if (GPIO_Pin == GPIO_PIN_0)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_btn_tick) >= 150U)
    {
      last_btn_tick = now;
      system_mode ^= 1U;
    }
  }
}
/* USER CODE END 4 */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  // [수정 5] Proteus용 내부 클럭(HSI 64MHz) 및 와치독용 LSI 설정
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) { Error_Handler(); }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) { Error_Handler(); }

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) { Error_Handler(); }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}