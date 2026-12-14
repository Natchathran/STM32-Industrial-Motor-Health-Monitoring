/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : STM32F411 Motor Health Monitor (PA1 Voltage, PA2 Current,
  *                   PB0 Hall EXTI0, PB1 Vibration, PA10 DS18B20)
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

/* ADC & analog scaling */
#define ADC_VREF                  3.3f
#define ADC_MAX_VALUE             4095.0f
#define VOLTAGE_DIVIDER_RATIO     0.20f     /* 5:1 voltage sensor divider */
#define ACS712_SENSITIVITY        0.066f    /* 66 mV/A for ACS712 30A */
#define ACS712_OUTPUT_DIVIDER     2.0f      /* 10k + 10k divider halves OUT */
#define ADC_SAMPLES_COUNT         16U
#define SAMPLE_DELAY_MS           100U

/* Hall sensor / RPM (PB0 - EXTI0) */
#define HALL_PULSES_PER_REV       1U
#define RPM_UPDATE_INTERVAL_MS    1000U

/* DS18B20 1-Wire (PA10 - DS18B20_DATA) */
#define DS18B20_PORT              DS18B20_DATA_GPIO_Port
#define DS18B20_PIN               DS18B20_DATA_Pin
#define DS18B20_CONVERSION_MS     750U

#define VOLTAGE_DISPLAY_MULTIPLIER  1.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN PV */
volatile float calibrated_voltage = 0.0f;

/* Voltage (PA1 / ADC1_IN1) */
volatile uint32_t voltage_adc_raw = 0U;
volatile float voltage_adc_pin = 0.0f;
volatile float measured_voltage = 0.0f;
volatile uint8_t voltage_valid = 0U;

/* Current (PA2 / ADC1_IN2) */
volatile uint32_t current_adc_raw = 0U;
volatile float current_adc_pin = 0.0f;
volatile float acs712_output_voltage = 0.0f;
volatile float acs712_zero_voltage = 2.4885f; /* Measured ~2.4885 V at 0 A */
volatile float measured_current = 0.0f;
volatile uint8_t current_valid = 0U;

/* RPM (PB0 / EXTI0) */
volatile uint32_t hall_pulse_count = 0U;
volatile uint32_t motor_rpm = 0U;
volatile uint32_t rpm_elapsed_ms = 0U;

/* Vibration (PB1) */
volatile GPIO_PinState vibration_state = GPIO_PIN_RESET;
volatile uint8_t vibration_detected = 0U;

/* Temperature (PA10 / DS18B20) */
volatile float motor_temperature = 0.0f;
volatile uint8_t temperature_valid = 0U;

/* Status flag */
volatile uint8_t sensors_initialized = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

static uint8_t ADC_ReadAveragedChannel(uint32_t channel, uint32_t *raw_out);
static void Sensors_ReadVoltageAndCurrent(void);
static void CurrentSensor_CalibrateZero(uint16_t samples);

static void RPM_Update(void);
static void Vibration_Read(void);

static void DWT_Init(void);
static void Delay_us(uint32_t us);

static uint8_t DS18B20_Reset(void);
static void DS18B20_WriteBit(uint8_t bit);
static uint8_t DS18B20_ReadBit(void);
static void DS18B20_WriteByte(uint8_t data);
static uint8_t DS18B20_ReadByte(void);
static float DS18B20_ReadTemperature(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == HALL_SENSOR_Pin)
    {
        static uint32_t last_pulse_ms = 0U;
        uint32_t now = HAL_GetTick();

        if ((now - last_pulse_ms) >= 10U) /* Ignore bounce within 10 ms */
        {
            last_pulse_ms = now;
            hall_pulse_count++;
        }
    }
}

static uint8_t ADC_ReadAveragedChannel(uint32_t channel, uint32_t *raw_out)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    uint32_t sum = 0U;

    sConfig.Channel = channel;
    sConfig.Rank = 1U;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;

    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        return 0U;
    }

    for (uint32_t i = 0U; i < ADC_SAMPLES_COUNT; i++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)
        {
            return 0U;
        }

        if (HAL_ADC_PollForConversion(&hadc1, 100U) != HAL_OK)
        {
            HAL_ADC_Stop(&hadc1);
            return 0U;
        }

        sum += HAL_ADC_GetValue(&hadc1);

        if (HAL_ADC_Stop(&hadc1) != HAL_OK)
        {
            return 0U;
        }
    }

    *raw_out = sum / ADC_SAMPLES_COUNT;
    return 1U;
}

static void Sensors_ReadVoltageAndCurrent(void)
{
    uint32_t raw = 0U;

    /* Voltage sensor: PA1 / ADC_CHANNEL_1 */
    if (ADC_ReadAveragedChannel(ADC_CHANNEL_1, &raw) != 0U)
    {
        voltage_adc_raw = raw;
        voltage_adc_pin = ((float)raw * ADC_VREF) / ADC_MAX_VALUE;
        measured_voltage = voltage_adc_pin / VOLTAGE_DIVIDER_RATIO;
        calibrated_voltage = measured_voltage * VOLTAGE_DISPLAY_MULTIPLIER;
        voltage_valid = 1U;
    }
    else
    {
        voltage_valid = 0U;
    }

    /* Current sensor: PA2 / ADC_CHANNEL_2 */
    if (ADC_ReadAveragedChannel(ADC_CHANNEL_2, &raw) != 0U)
    {
        current_adc_raw = raw;
        current_adc_pin = ((float)raw * ADC_VREF) / ADC_MAX_VALUE;
        acs712_output_voltage = current_adc_pin * ACS712_OUTPUT_DIVIDER;
        measured_current = (acs712_output_voltage - acs712_zero_voltage) / 0.066f;
        current_valid = 1U;
    }
    else
    {
        current_valid = 0U;
    }
}

static void CurrentSensor_CalibrateZero(uint16_t samples)
{
    uint32_t raw = 0U;
    float sum_volts = 0.0f;
    uint16_t valid_count = 0U;

    for (uint16_t i = 0U; i < samples; i++)
    {
        if (ADC_ReadAveragedChannel(ADC_CHANNEL_2, &raw) != 0U)
        {
            float pin_v = ((float)raw * ADC_VREF) / ADC_MAX_VALUE;
            sum_volts += pin_v * ACS712_OUTPUT_DIVIDER;
            valid_count++;
        }
        HAL_Delay(20U);
    }

    if (valid_count > 0U)
    {
        acs712_zero_voltage = sum_volts / (float)valid_count;
    }
}



static void RPM_Update(void)
{
    static uint32_t previous_time = 0U;
    uint32_t current_time = HAL_GetTick();
    uint32_t elapsed = current_time - previous_time;

    if (elapsed >= RPM_UPDATE_INTERVAL_MS)
    {
        uint32_t pulses;

        __disable_irq();
        pulses = hall_pulse_count;
        hall_pulse_count = 0U;
        __enable_irq();

        rpm_elapsed_ms = elapsed;

        if (HALL_PULSES_PER_REV > 0U)
        {
            motor_rpm = (uint32_t)(((uint64_t)pulses * 60000ULL) /
                                   ((uint64_t)elapsed * HALL_PULSES_PER_REV));
        }

        previous_time = current_time;
    }
}

static void Vibration_Read(void)
{
    vibration_state = HAL_GPIO_ReadPin(VIBRATION_SENSOR_GPIO_Port, VIBRATION_SENSOR_Pin);
    vibration_detected = (vibration_state == GPIO_PIN_SET) ? 1U : 0U;
}

static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (SystemCoreClock / 1000000U) * us;

    while (((uint32_t)(DWT->CYCCNT - start)) < cycles)
    {
    }
}

static uint8_t DS18B20_Reset(void)
{
    uint8_t presence;

    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
    Delay_us(480U);

    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
    Delay_us(70U);

    presence = (HAL_GPIO_ReadPin(DS18B20_PORT, DS18B20_PIN) == GPIO_PIN_RESET) ? 1U : 0U;
    Delay_us(410U);

    return presence;
}

static void DS18B20_WriteBit(uint8_t bit)
{
    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);

    if (bit != 0U)
    {
        Delay_us(6U);
        HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
        Delay_us(64U);
    }
    else
    {
        Delay_us(60U);
        HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
        Delay_us(10U);
    }
}

static uint8_t DS18B20_ReadBit(void)
{
    uint8_t bit;

    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_RESET);
    Delay_us(3U);

    HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);
    Delay_us(10U);

    bit = (HAL_GPIO_ReadPin(DS18B20_PORT, DS18B20_PIN) == GPIO_PIN_SET) ? 1U : 0U;
    Delay_us(53U);

    return bit;
}

static void DS18B20_WriteByte(uint8_t data)
{
    for (uint8_t i = 0U; i < 8U; i++)
    {
        DS18B20_WriteBit((uint8_t)(data & 0x01U));
        data >>= 1U;
    }
}

static uint8_t DS18B20_ReadByte(void)
{
    uint8_t data = 0U;

    for (uint8_t i = 0U; i < 8U; i++)
    {
        if (DS18B20_ReadBit() != 0U)
        {
            data |= (uint8_t)(1U << i);
        }
    }

    return data;
}

static float DS18B20_ReadTemperature(void)
{
    uint8_t lsb;
    uint8_t msb;
    int16_t raw_temperature;

    if (DS18B20_Reset() == 0U)
    {
        return -127.0f;
    }

    DS18B20_WriteByte(0xCCU);  /* Skip ROM */
    DS18B20_WriteByte(0x44U);  /* Convert T */

    HAL_Delay(DS18B20_CONVERSION_MS);

    if (DS18B20_Reset() == 0U)
    {
        return -127.0f;
    }

    DS18B20_WriteByte(0xCCU);  /* Skip ROM */
    DS18B20_WriteByte(0xBEU);  /* Read Scratchpad */

    lsb = DS18B20_ReadByte();
    msb = DS18B20_ReadByte();

    raw_temperature = (int16_t)(((uint16_t)msb << 8U) | lsb);
    return (float)raw_temperature / 16.0f;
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
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  DWT_Init();

  /* Release open-drain DS18B20 1-Wire bus on PA10 */
  HAL_GPIO_WritePin(DS18B20_PORT, DS18B20_PIN, GPIO_PIN_SET);

  /* Keep motor OFF during startup zero-current calibration */
  CurrentSensor_CalibrateZero(50U);

  sensors_initialized = 1U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 1. Voltage (PA1) and Current (PA2) */
    Sensors_ReadVoltageAndCurrent();

    /* 2. Motor RPM (PB0 EXTI0) */
    RPM_Update();

    /* 3. Vibration (PB1) */
    Vibration_Read();

    /* 4. Temperature (PA10 DS18B20) */
    motor_temperature = DS18B20_ReadTemperature();
    temperature_valid = (motor_temperature == -127.0f) ? 0U : 1U;

    HAL_Delay(SAMPLE_DELAY_MS);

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure PA1 and PA2 as analog inputs for ADC */
  GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DS18B20_DATA_GPIO_Port, DS18B20_DATA_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : HALL_SENSOR_Pin */
  GPIO_InitStruct.Pin = HALL_SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(HALL_SENSOR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : VIBRATION_SENSOR_Pin */
  GPIO_InitStruct.Pin = VIBRATION_SENSOR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(VIBRATION_SENSOR_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DS18B20_DATA_Pin */
  GPIO_InitStruct.Pin = DS18B20_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DS18B20_DATA_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(HALL_SENSOR_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(HALL_SENSOR_EXTI_IRQn);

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
