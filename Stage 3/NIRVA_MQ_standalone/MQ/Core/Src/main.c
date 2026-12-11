/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : NIRVA_MQ - MQ-4 + MQ-7 + MQ-2 baseline logger (standalone test)
  *
  * Pins : MQ-4 on PA0 (ADC IN0), MQ-7 on PA1 (ADC IN1), MQ-2 on PA3 (ADC IN3)
  *        each AO goes through a divider (about 0.6), code undoes it.
  * UART : USART1 PA9 (TX) / PA10 (RX), 115200 8N1, PuTTY on COM9
  * Log  : MQ_HDR (once), MQ,... every 5 s, MQ1M,... every minute
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    const char *name;
    uint32_t    adc_ch;
    uint32_t    div_num;   /* Vpin = Vao * num / den                            */
    uint32_t    div_den;   /* 6/10 = four-10k build, 5/10 = two-10k build       */
} mq_cfg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MQ_N_CH            3
#define MQ_N_AVG           16U      /* samples averaged per reading             */
#define MQ_VREFINT_NOM_MV  1200UL   /* typical internal reference (datasheet)   */
#define MQ_CSV_EVERY_S     5U       /* one MQ line every N seconds              */
#define MQ_SUM_EVERY_S     60U      /* samples per summary line = 1 minute      */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* Channel order here = column order in every log line: MQ4, MQ7, MQ2 */
static const mq_cfg_t mq_cfg[MQ_N_CH] = {
    { "MQ4", ADC_CHANNEL_0, 6U, 10U },   /* PA0  methane, low range              */
    { "MQ7", ADC_CHANNEL_1, 6U, 10U },   /* PA1  carbon monoxide                 */
    { "MQ2", ADC_CHANNEL_3, 6U, 10U },   /* PA3  methane/combustible, high range */
};

static uint32_t mq_raw[MQ_N_CH];
static uint32_t mq_ao[MQ_N_CH];      /* sensor AO voltage in mV (divider undone) */
static uint32_t mq_sum[MQ_N_CH];
static uint32_t mq_min[MQ_N_CH];
static uint32_t mq_max[MQ_N_CH];
static uint32_t mq_cnt;              /* samples in the current minute            */
static uint32_t mq_n;                /* samples since mq_init                    */
static uint32_t mq_minutes;          /* summary lines printed since mq_init      */
static uint32_t mq_vdd;              /* real supply in mV, from VREFINT          */
static uint32_t mq_next_ms;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void log_str(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100);
}

static uint32_t mq_adc_once(uint32_t channel)
{
    ADC_ChannelConfTypeDef c = {0};
    c.Channel      = channel;
    c.Rank         = ADC_REGULAR_RANK_1;
    c.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;   /* long: source is a divider */
    if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) return 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK) {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    uint32_t v = HAL_ADC_GetValue(&hadc1);
    HAL_ADC_Stop(&hadc1);
    return v;
}

static uint32_t mq_adc_avg(uint32_t channel, uint32_t n)
{
    uint32_t s = 0;
    (void)mq_adc_once(channel);          /* dummy read: lets the sample cap settle */
    for (uint32_t i = 0; i < n; i++) s += mq_adc_once(channel);
    return s / n;
}

/* Vdd = 1200 mV * 4096 / (raw count of the internal 1.2 V reference) */
static uint32_t mq_vdd_mv(void)
{
    uint32_t r = mq_adc_avg(ADC_CHANNEL_VREFINT, MQ_N_AVG);
    if (r == 0U) return 0U;
    return (MQ_VREFINT_NOM_MV * 4096UL) / r;
}

static void mq_stat_reset(void)
{
    mq_cnt = 0;
    for (int i = 0; i < MQ_N_CH; i++) {
        mq_sum[i] = 0;
        mq_min[i] = 0xFFFFFFFFUL;
        mq_max[i] = 0;
    }
}

static void mq_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &g);

    HAL_ADCEx_Calibration_Start(&hadc1);
    mq_stat_reset();
    mq_n = 0;
    mq_minutes = 0;
    mq_next_ms = HAL_GetTick() + 1000U;
    log_str("MQ_HDR,t_s,vdd_mv,mq4_raw,mq4_ao_mv,mq7_raw,mq7_ao_mv,mq2_raw,mq2_ao_mv\r\n");
}

/* Call every pass of the main loop. It measures once per second (no drift,
 * the next time is always previous + 1000 ms) and never blocks for long. */
static void mq_task(void)
{
    char line[160];

    if ((int32_t)(HAL_GetTick() - mq_next_ms) < 0) return;
    mq_next_ms += 1000U;
    mq_n++;

    mq_vdd = mq_vdd_mv();
    for (int i = 0; i < MQ_N_CH; i++) {
        mq_raw[i] = mq_adc_avg(mq_cfg[i].adc_ch, MQ_N_AVG);
        uint32_t pin_mv = (mq_raw[i] * mq_vdd) / 4096U;
        mq_ao[i] = (pin_mv * mq_cfg[i].div_den) / mq_cfg[i].div_num;
        mq_sum[i] += mq_ao[i];
        if (mq_ao[i] < mq_min[i]) mq_min[i] = mq_ao[i];
        if (mq_ao[i] > mq_max[i]) mq_max[i] = mq_ao[i];
    }
    mq_cnt++;

    if ((mq_n % MQ_CSV_EVERY_S) == 0U) {
        snprintf(line, sizeof(line), "MQ,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\r\n",
                 (unsigned long)(HAL_GetTick() / 1000U), (unsigned long)mq_vdd,
                 (unsigned long)mq_raw[0], (unsigned long)mq_ao[0],
                 (unsigned long)mq_raw[1], (unsigned long)mq_ao[1],
                 (unsigned long)mq_raw[2], (unsigned long)mq_ao[2]);
        log_str(line);
        if (mq_vdd < 3000U) log_str("WARN,vdd below 3000 mV\r\n");
    }

    if (mq_cnt >= MQ_SUM_EVERY_S) {
        mq_minutes++;
        snprintf(line, sizeof(line), "MQ1M,min=%lu,vdd=%lu",
                 (unsigned long)mq_minutes, (unsigned long)mq_vdd);
        log_str(line);
        for (int i = 0; i < MQ_N_CH; i++) {
            snprintf(line, sizeof(line), " | %s mean=%lu min=%lu max=%lu",
                     mq_cfg[i].name,
                     (unsigned long)(mq_sum[i] / mq_cnt),
                     (unsigned long)mq_min[i],
                     (unsigned long)mq_max[i]);
            log_str(line);
        }
        log_str("\r\n");
        mq_stat_reset();
    }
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  log_str("\r\n--- NIRVA_MQ: MQ-4 + MQ-7 + MQ-2 baseline logger ---\r\n");
  {
      char s[96];
      snprintf(s, sizeof(s), "SYSCLK=%lu Hz PCLK2=%lu Hz (expect 72000000 and 72000000)\r\n",
               (unsigned long)HAL_RCC_GetSysClockFreq(),
               (unsigned long)HAL_RCC_GetPCLK2Freq());
      log_str(s);
  }
  mq_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    mq_task();
    HAL_Delay(10);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
