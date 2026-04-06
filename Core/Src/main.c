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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile float g_targetTurns = 40.0f;
volatile float g_targetRPM   = 140.0f;
volatile uint8_t g_direction = 1;
volatile uint8_t g_startMove = 0;
volatile uint8_t g_motorBusy = 0;

volatile uint8_t g_usePedalMode = 1;   // 1: pedal mod, 0: Live Expressions
volatile uint32_t g_lastMoveSteps = 0;
volatile uint32_t buton_count = 0;

typedef struct
{
	GPIO_TypeDef* STEP_Port;
	uint16_t STEP_Pin;
	GPIO_TypeDef* DIR_Port;
	uint16_t DIR_Pin;
	GPIO_TypeDef* EN_Port;
	uint16_t EN_Pin;
} Stepper_t;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
uint8_t Pedal_Read(void);
uint8_t Pedal_Pressed_Event(void);
void delay_us(uint32_t us);
void step_pulse_motor(Stepper_t* m);
void Stepper_MoveTurns(Stepper_t *m, float turns, float rpm, uint8_t dir);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define DEBOUNCE_MS 20

uint8_t Pedal_Read(void)
{
	static uint8_t last_raw_state = GPIO_PIN_SET;   // son ham okuma
	static uint8_t stable_state = GPIO_PIN_SET;     // debounce edilmiş durum
	static uint32_t last_change_time = 0;

	uint8_t raw_state = HAL_GPIO_ReadPin(PEDAL_GPIO_Port, PEDAL_Pin);

	// Ham giriş değiştiyse zaman bilgisini güncelle
	if (raw_state != last_raw_state)
	{
		last_change_time = HAL_GetTick();
		last_raw_state = raw_state;
	}

	// Yeni durum yeterince uzun süre sabit kaldıysa kabul et
	if ((HAL_GetTick() - last_change_time) >= DEBOUNCE_MS)
	{
		stable_state = raw_state;
	}

	return stable_state;
}

uint8_t Pedal_Pressed_Event(void)
{
	static uint8_t last_stable_state = GPIO_PIN_SET;
	uint8_t current_stable_state = Pedal_Read();

	// Pull-up girişte:
	// bırakılmış = SET
	// basılı     = RESET
	if ((last_stable_state == GPIO_PIN_SET) &&
			(current_stable_state == GPIO_PIN_RESET))
	{
		last_stable_state = current_stable_state;
		return 1;
	}

	last_stable_state = current_stable_state;
	return 0;
}

#define MOTOR_STEPS_PER_REV     200.0f
#define MICROSTEP_DIV           1.0f
#define EFFECTIVE_STEPS_PER_REV (MOTOR_STEPS_PER_REV * MICROSTEP_DIV)

#define STEP_PULSE_HIGH_US      10
#define STEP_PULSE_LOW_US       10

#define MIN_RPM                 1.0f
#define MAX_RPM                 1000.0f


Stepper_t motor1 = {STEP_1_GPIO_Port, STEP_1_Pin,
		DIR_1_GPIO_Port,  DIR_1_Pin,
		EN_1_GPIO_Port,   EN_1_Pin};

Stepper_t motor2 = {STEP_2_GPIO_Port, STEP_2_Pin,
		DIR_2_GPIO_Port,  DIR_2_Pin,
		EN_1_GPIO_Port,   EN_1_Pin};
Stepper_t motor3 = {STEP_3_GPIO_Port, STEP_3_Pin,
		DIR_3_GPIO_Port,  DIR_3_Pin,
		EN_1_GPIO_Port,   EN_1_Pin};

void delay_us(uint32_t us)
{
	__HAL_TIM_SET_COUNTER(&htim2, 0);
	while (__HAL_TIM_GET_COUNTER(&htim2) < us);
}

void step_pulse_motor(Stepper_t* m)
{
	HAL_GPIO_WritePin(m->STEP_Port, m->STEP_Pin, GPIO_PIN_SET);
	delay_us(STEP_PULSE_HIGH_US);

	HAL_GPIO_WritePin(m->STEP_Port, m->STEP_Pin, GPIO_PIN_RESET);
	delay_us(STEP_PULSE_LOW_US);
}

void Stepper_MoveTurns_WithRamp(Stepper_t *m, float turns, float target_rpm, uint8_t dir)
{
    if (m == NULL || turns <= 0.0f) return;

    // Ayarlar
    float start_rpm = 20.0f;       // Kalkış hızı (Ötmeyeceği düşük bir hız)
    float accel_steps_pct = 0.1f;  // Yolun %20'si hızlanma, %20'si yavaşlama olsun

    uint32_t totalSteps = (uint32_t)(turns * EFFECTIVE_STEPS_PER_REV + 0.5f);
    uint32_t accelSteps = (uint32_t)(totalSteps * accel_steps_pct);

    // Eğer toplam adım çok azsa rampayı iptal et veya küçült
    if (accelSteps > totalSteps / 2) accelSteps = totalSteps / 2;

    HAL_GPIO_WritePin(m->DIR_Port, m->DIR_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->EN_Port, m->EN_Pin, GPIO_PIN_RESET); // Enable

    g_motorBusy = 1;
    float current_rpm = start_rpm;

    for (uint32_t i = 0; i < totalSteps; i++)
    {
        // 1. Hızlanma Bölgesi
        if (i < accelSteps) {
            current_rpm = start_rpm + ((target_rpm - start_rpm) * ((float)i / accelSteps));
        }
        // 2. Yavaşlama Bölgesi
        else if (i > (totalSteps - accelSteps)) {
            uint32_t stepsLeft = totalSteps - i;
            current_rpm = start_rpm + ((target_rpm - start_rpm) * ((float)stepsLeft / accelSteps));
        }
        // 3. Sabit Hız Bölgesi
        else {
            current_rpm = target_rpm;
        }

        // RPM'i gecikmeye (mikrosaniye) çevir
        float stepsPerSecond = (current_rpm * EFFECTIVE_STEPS_PER_REV) / 60.0f;
        uint32_t periodUs = (uint32_t)(1000000.0f / stepsPerSecond);

        uint32_t extraDelayUs = 0;
        if (periodUs > (STEP_PULSE_HIGH_US + STEP_PULSE_LOW_US)) {
            extraDelayUs = periodUs - (STEP_PULSE_HIGH_US + STEP_PULSE_LOW_US);
        }

        // Adım at
        step_pulse_motor(m);
        if (extraDelayUs > 0) delay_us(extraDelayUs);
    }

    g_motorBusy = 0;
    HAL_GPIO_WritePin(m->EN_Port, m->EN_Pin, GPIO_PIN_SET); // Disable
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
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1)
	{
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		if ((Pedal_Pressed_Event() == 1) && (g_motorBusy == 0))
		{
			buton_count++;
			Stepper_MoveTurns_WithRamp(&motor1, g_targetTurns, g_targetRPM, g_direction);
//			Stepper_MoveTurns(&motor2, g_targetTurns, g_targetRPM, g_direction);
//			Stepper_MoveTurns(&motor3, g_targetTurns, g_targetRPM, g_direction);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 84;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, STEP_2_Pin|STEP_3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, STEP_1_Pin|DIR_1_Pin|EN_1_Pin|LD2_Pin
                          |DIR_2_Pin|DIR_3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : STEP_2_Pin STEP_3_Pin */
  GPIO_InitStruct.Pin = STEP_2_Pin|STEP_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : STEP_1_Pin DIR_1_Pin EN_1_Pin LD2_Pin
                           DIR_2_Pin DIR_3_Pin */
  GPIO_InitStruct.Pin = STEP_1_Pin|DIR_1_Pin|EN_1_Pin|LD2_Pin
                          |DIR_2_Pin|DIR_3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PEDAL_Pin */
  GPIO_InitStruct.Pin = PEDAL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(PEDAL_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
