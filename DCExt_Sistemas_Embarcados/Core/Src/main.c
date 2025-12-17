/* USER CODE BEGIN Header */
/**
  **************************
  * @file           : main.c
  * @brief          : Main program body
  **************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  **************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    uint8_t channel;
    uint8_t data[2];
    void (*complete_callback)(uint8_t channel, uint8_t value);
} pcf8591_request_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PCF8591_ADDRESS (0x48 << 1)
#define SINE_SAMPLES 64
#define DAC_AMPLITUDE_MAX 255U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac1;

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t rx_byte = 0;
volatile char rx_buffer[64];
volatile uint8_t rx_index = 0;
volatile uint8_t status = 1;
volatile uint8_t i2c_tx_complete = 0;
volatile uint8_t i2c_rx_complete = 0;
uint8_t analog_data[2];
uint8_t dac_data[2];
pcf8591_request_t current_request;

volatile uint8_t latest_ldr = 0;
volatile uint8_t latest_pot = 0;
volatile uint8_t adc_updated_ldr = 0;
volatile uint8_t i2c_busy = 0;

/* DAC waveform */
uint8_t sine_table[SINE_SAMPLES];

uint32_t last_button_tick = 0;
const uint32_t BUTTON_DEBOUNCE_MS = 200;

uint8_t next_i2c_channel = 0;
uint32_t last_i2c_read_ms = 0;

/* DAC sample control */
uint32_t last_dac_sample_ms = 0;
const uint32_t DAC_SAMPLE_INTERVAL_MS = 2;
uint32_t dac_sample_index = 0;
uint8_t current_dac_amplitude = 0;

/* Status update */
uint32_t last_status_update = 0;
const uint32_t STATUS_UPDATE_INTERVAL_MS = 1000;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_DAC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void PCF8591_ReadAsync(uint8_t channel, void (*callback)(uint8_t, uint8_t)) {
    current_request.channel = channel;
    current_request.complete_callback = callback;
    i2c_busy = 1;
    uint8_t config_byte = 0x40 | (channel & 0x03);

    HAL_StatusTypeDef status = HAL_I2C_Master_Transmit_DMA(&hi2c1, PCF8591_ADDRESS, &config_byte, 1);

    if (status != HAL_OK) {
        char msg[32];
        int n = snprintf(msg, sizeof(msg), "I2C TX DMA Error: %d\r\n", status);
        HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, n);
        i2c_busy = 0;
    }
}

void adc_store_callback(uint8_t channel, uint8_t value) {
    if (channel == 0) {
        latest_ldr = value;
        adc_updated_ldr = 1;
    } else if (channel == 3) {
        latest_pot = value;
    }
}

void send_status_update(void) {
    uint32_t now = HAL_GetTick();

    if (now - last_status_update >= STATUS_UPDATE_INTERVAL_MS) {
        last_status_update = now;

        char msg[64];
        int n = snprintf(msg, sizeof(msg),
                         "M%d | LDR: %u | POT: %u | DAC: %u | Busy: %d\r\n",
                         status, latest_ldr, latest_pot, current_dac_amplitude, i2c_busy);
        HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, n);
    }
}

void generate_sine_table(uint8_t amplitude) {

    for (int i = 0; i < SINE_SAMPLES; ++i) {
        double t = (double)i / (double)SINE_SAMPLES;
        double s = sin(2.0 * M_PI * t);
        double half_amp = ((double)amplitude) / 2.0;
        double center = 127.0;
        double v = center + s * half_amp;
        if (v < 0.0) v = 0.0;
        if (v > 255.0) v = 255.0;
        sine_table[i] = (uint8_t)(v + 0.5);
    }
}

void start_dac_output(void) {
    HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
    dac_sample_index = 0;
    last_dac_sample_ms = HAL_GetTick();
}

void stop_dac_output(void) {
    HAL_DAC_Stop(&hdac1, DAC_CHANNEL_1);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	generate_sine_table(0);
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
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_DAC1_Init();
  /* USER CODE BEGIN 2 */

  HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1);

  /* Link DMA to I2C */
  __HAL_LINKDMA(&hi2c1, hdmarx, hdma_i2c1_rx);
  __HAL_LINKDMA(&hi2c1, hdmatx, hdma_i2c1_tx);

  /* start DAC idle */
  HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
  HAL_DAC_Stop(&hdac1, DAC_CHANNEL_1);

  char msg[] = "Sistema iniciado com I2C DMA\r\n";
  HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, strlen(msg));

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t pwm_cycle_start = HAL_GetTick();
  const uint32_t pwm_period_ms = 20;

  while (1)
  {
	uint32_t now = HAL_GetTick();

	send_status_update();

	if ((now - last_i2c_read_ms) >= 100U && !i2c_busy) {
		last_i2c_read_ms = now;
		if (next_i2c_channel == 0) {
			next_i2c_channel = 3;
			PCF8591_ReadAsync(0, adc_store_callback);
		} else {
			next_i2c_channel = 0;
			PCF8591_ReadAsync(3, adc_store_callback);
		}
	}


	if (adc_updated_ldr) {
		adc_updated_ldr = 0;

		uint8_t amp = (uint8_t)(( (uint32_t)latest_ldr * (uint32_t)DAC_AMPLITUDE_MAX) / 255U);
		current_dac_amplitude = amp;
		generate_sine_table(current_dac_amplitude);
	}

	if (status == 1 || status == 3) {

		uint32_t on_time = (pwm_period_ms * (uint32_t)latest_pot) / 255U;
		if ((now - pwm_cycle_start) >= pwm_period_ms) {
			pwm_cycle_start = now;
		}
		if ((now - pwm_cycle_start) < on_time) {
			HAL_GPIO_WritePin(GPIOA, LD2_Pin, GPIO_PIN_SET);
		} else {
			HAL_GPIO_WritePin(GPIOA, LD2_Pin, GPIO_PIN_RESET);
		}
	} else {

		HAL_GPIO_WritePin(GPIOA, LD2_Pin, GPIO_PIN_RESET);
	}

	if (status == 2 || status == 3) {
		static uint8_t dac_running = 0;
		if (!dac_running) {
			start_dac_output();
			dac_running = 1;
		}

		if ((now - last_dac_sample_ms) >= DAC_SAMPLE_INTERVAL_MS) {
			last_dac_sample_ms = now;
			uint8_t v = sine_table[dac_sample_index];

			HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_8B_R, (uint32_t)v);
			dac_sample_index++;
			if (dac_sample_index >= SINE_SAMPLES) dac_sample_index = 0;
		}
	} else {

		static uint8_t dac_running = 0;
		if (dac_running) {
			stop_dac_output();
			dac_running = 0;
		}
	}

	HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_ENABLE;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10707DBC;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);
  /* DMA1_Channel7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel7_IRQn);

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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_13) {
        uint32_t now = HAL_GetTick();
        if ((now - last_button_tick) > BUTTON_DEBOUNCE_MS) {
            last_button_tick = now;
            status = (status % 3) + 1;
            char msg[32];
            int n = snprintf(msg, sizeof(msg), "Mode changed to %u\r\n", status);
            HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, n);
        }
    }
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c == &hi2c1 && current_request.complete_callback != NULL) {

        HAL_StatusTypeDef status = HAL_I2C_Master_Receive_DMA(&hi2c1, PCF8591_ADDRESS, current_request.data, 2);

        if (status != HAL_OK) {
            char msg[32];
            int n = snprintf(msg, sizeof(msg), "I2C RX DMA Start Error: %d\r\n", status);
            HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, n);
            i2c_busy = 0;
        }
    }
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) {

        if (current_request.complete_callback) {
            current_request.complete_callback(current_request.channel, current_request.data[1]);
        }
        i2c_busy = 0;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) {
        char msg[32];
        int n = snprintf(msg, sizeof(msg), "I2C Error: 0x%08lX\r\n", hi2c->ErrorCode);
        HAL_UART_Transmit_IT(&huart2, (uint8_t*)msg, n);
        i2c_busy = 0;
    }
}
/* USER CODE END 4 */
j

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
     ex: printf("Wrong parameters value: file %s on line %lu\r\n", file, line); */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
