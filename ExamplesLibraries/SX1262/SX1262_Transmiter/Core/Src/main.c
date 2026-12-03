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
#include "SX1262.h"
#include "ANSII_Codes.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* -- LEDs de la STM32F429I-DISC1 -- */
#define LED_PORT            GPIOG
#define LED_VERDE           GPIO_PIN_13   /**< Encendido tras Init, conmuta en cada paquete del bucle */
#define LED_ROJO            GPIO_PIN_14   /**< Parpadea en Error_Handler */

/* -- Enlace de demostración: el receptor (SX1262_Receiver) debe usar la misma lora_cfg -- */
#define SX_PERIODO_TX_MS    5000U         /**< Un paquete cada 5 s en el bucle principal */

/* -- Tolerancias de la batería de pruebas (ajustables) --
 * El tiempo de TX se mide con HAL_GetTick, que corre sobre el HSI (±1 % a 25 °C,
 * hasta ±4 % en temperatura): margen relativo + margen fijo por el armado SPI */
#define SX_TOA_TOL_PCT      10U           /**< Tolerancia relativa del ToA medido frente al calculado */
#define SX_TOA_TOL_MS       15U           /**< Margen fijo: armado SPI, rampa del PA y lectura del IRQ */
#define SX_RX_TIMEOUT_MS    200U          /**< Timeout de la RX bloqueante sin emisor */
#define SX_RSSI_MIN         (-150)        /**< RSSI instantáneo admisible sin emisor cercano [dBm] */
#define SX_RSSI_MAX         (-40)
#define SX_FSK_BITRATE      4800U         /**< Bitrate lento para que el ToA FSK sea medible (~62 ms) */
#define SX_FSK_FIJO_LEN     16U           /**< payload_len del test de longitud fija */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* Fail-fast: imprime la línea y el estado devuelto antes de ir a Error_Handler */
#define SX_EXPECT(x, esp)  do { SX1262_Status_t st_ = (x); if (st_ != (esp)) { \
		printf("Linea %d: estado %d, esperado %d\r\n", __LINE__, (int)st_, (int)(esp)); \
		Error_Handler(); } } while (0)
#define SX_CHECK(x)        SX_EXPECT((x), SX1262_OK)
#define SX_ASSERT(c)       do { if (!(c)) { printf("Linea %d: %s\r\n", __LINE__, #c); \
		Error_Handler(); } } while (0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* -- Configuración del enlace de demostración (idéntica en el receptor) -- */
static const lora_config_t lora_cfg = {
    .frequency        = 915000000,           /* 915 MHz */
    .spreading_factor = 11,                  /* SF11 */
    .bandwidth        = BW_250_KHZ,
    .coding_rate      = CR_4_5,
    .tx_power         = 20,                  /* +20 dBm */
    .preamble_len     = 8,
    .iq_inverted      = false,
    .network_mode     = LORA_NETWORK_PUBLIC, /* Sync word 0x34 */
    .lora_sync_word   = 0,
    .config_pending   = false
};

/* -- Configuración que deja SX1262_Init() (README de la librería, "por defecto") -- */
static const lora_config_t lora_defecto = {
    .frequency        = 915000000,
    .spreading_factor = 7,
    .bandwidth        = BW_125_KHZ,
    .coding_rate      = CR_4_5,
    .tx_power         = 22,
    .preamble_len     = 12,
    .iq_inverted      = false,
    .network_mode     = LORA_NETWORK_PRIVATE,
    .lora_sync_word   = 0,
    .config_pending   = false
};

static uint8_t  msg[] = "Prueba LoRa SX1262";   /**< Payload corto de las pruebas */
static uint8_t  grande[255];                     /**< Payload máximo / paquete largo del Abort */
static char     tx_buf[64];
static uint32_t paquete = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint32_t SX_ToA_ms(uint8_t len, const lora_config_t* c);
static uint32_t SX_FskToA_ms(uint8_t len, const fsk_config_t* f);
static void SX_CheckToA(uint32_t medido, uint32_t esperado);
static void SX_TxMedido(uint8_t* data, uint8_t len);
static bool SX_EsperarDio(uint32_t timeout_ms);
static void SX_CheckConfig(const lora_config_t* esp);
static void SX_TestSuite(void);
static void SX_TestPreInit(void);
static void SX_TestConfig(void);
static void SX_TestModulacion(void);
static void SX_TestTransmitIT(void);
static void SX_TestAbort(void);
static void SX_TestRecepcion(void);
static void SX_TestFSK(void);
static void SX_TestSleep(void);
static void SX_TestPresets(void);
static void SX_TestErrores(void);
static void SX_TestDeInit(void);
static void SX_TestReInit(void);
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
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "SX1262 TRANSMISOR TEST" COLOR_RESET "\r\n");
  memset(grande, 'A', sizeof(grande));
  SX_TestPreInit();

  SX_CHECK(SX1262_Init(&hspi1,
                       SX_NSS_GPIO_Port,  SX_NSS_Pin,
                       SX_BUSY_GPIO_Port, SX_BUSY_Pin,
                       SX_DIO_GPIO_Port,  SX_DIO_Pin,
                       SX_RST_GPIO_Port,  SX_RST_Pin));
  HAL_GPIO_WritePin(LED_PORT, LED_VERDE, GPIO_PIN_SET);

  /* -- La suite se ejecuta una sola vez: transmite con varias configuraciones
   *    (presets Meshtastic en 906.875 MHz, FSK) y no debe mezclarse con el enlace
   *    de demostración que escucha el receptor -- */
  SX_TestSuite();
  printf(COLOR_BOLD COLOR_GREEN "Todas las pruebas OK" COLOR_RESET "\r\n");

  /* -- Enlace de demostración: un paquete numerado cada SX_PERIODO_TX_MS -- */
  printf(COLOR_YELLOW "[Enlace]" COLOR_RESET " 915 MHz SF11 BW250 CR4/5 +20 dBm, red publica\r\n");
  SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
  uint32_t ultimo_tx = HAL_GetTick() - SX_PERIODO_TX_MS;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if ((HAL_GetTick() - ultimo_tx) >= SX_PERIODO_TX_MS)
	  {
		  ultimo_tx = HAL_GetTick();
		  int n = snprintf(tx_buf, sizeof(tx_buf), "%s [%lu]", (const char*)msg, (unsigned long)++paquete);
		  SX_CHECK(SX1262_LoRa_Transmit((uint8_t*)tx_buf, (uint8_t)n));
		  printf("TX %s (%lu ms)\r\n", tx_buf, (unsigned long)(HAL_GetTick() - ultimo_tx));
		  HAL_GPIO_TogglePin(LED_PORT, LED_VERDE);
	  }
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SX_NSS_GPIO_Port, SX_NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SX_RST_GPIO_Port, SX_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_13|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : SX_DIO_Pin */
  GPIO_InitStruct.Pin = SX_DIO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX_DIO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX_NSS_Pin */
  GPIO_InitStruct.Pin = SX_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(SX_NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX_BUSY_Pin */
  GPIO_InitStruct.Pin = SX_BUSY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(SX_BUSY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SX_RST_Pin */
  GPIO_InitStruct.Pin = SX_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SX_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PG13 PG14 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* printf por USART1 (PA9, VCP del ST-LINK): syscalls.c redirige _write a esta función débil */
int __io_putchar(int ch)
{
	uint8_t c = (uint8_t)ch;
	HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
	return ch;
}

/* ToA LoRa calculado aquí, independiente de la librería (datasheet SX1262 §6.1.4,
 * header explícito y CRC activo). Solo BW 125/250/500 kHz y SF7-SF12 */
static uint32_t SX_ToA_ms(uint8_t len, const lora_config_t* c)
{
	uint32_t bw = 0;

	switch (c->bandwidth)
	{
		case BW_125_KHZ: bw = 125000U; break;
		case BW_250_KHZ: bw = 250000U; break;
		case BW_500_KHZ: bw = 500000U; break;
		default: break;
	}
	SX_ASSERT(bw != 0U && c->spreading_factor >= 7U && c->spreading_factor <= 12U);

	const int32_t  sf      = c->spreading_factor;
	const uint32_t tsym_us = (uint32_t)(((uint64_t)1U << sf) * 1000000ULL / bw);
	const int32_t  de      = (tsym_us >= 16380U) ? 1 : 0;   /* LDRO obligatorio desde 16.38 ms */
	const int32_t  num     = 8 * (int32_t)len - 4 * sf + 28 + 16;
	const int32_t  den     = 4 * (sf - 2 * de);
	const int32_t  bloques = (num > 0) ? (num + den - 1) / den : 0;
	const uint32_t n_pl    = 8U + (uint32_t)bloques * ((uint32_t)c->coding_rate + 4U);

	/* ToA = (Npreámbulo + 4.25 + Npayload) * Tsym, en cuartos de símbolo */
	return (uint32_t)((((uint64_t)c->preamble_len + n_pl) * 4U + 17U) * tsym_us / 4000U);
}

/* ToA FSK: preámbulo + sync word + byte de longitud (solo variable) + payload + CRC */
static uint32_t SX_FskToA_ms(uint8_t len, const fsk_config_t* f)
{
	uint32_t crc = 0;

	switch (f->crc_type)
	{
		case FSK_CRC_1_BYTE: case FSK_CRC_1_BYTE_INV: crc = 1U; break;
		case FSK_CRC_2_BYTE: case FSK_CRC_2_BYTE_INV: crc = 2U; break;
		default: break;
	}
	const uint32_t bytes = f->preamble_len + f->sync_word_len + (f->fixed_length ? 0U : 1U) + len + crc;
	return bytes * 8000U / f->bitrate;
}

static void SX_CheckToA(uint32_t medido, uint32_t esperado)
{
	const uint32_t tol = esperado * SX_TOA_TOL_PCT / 100U;

	if (medido + tol + 1U < esperado || medido > esperado + tol + SX_TOA_TOL_MS)
	{
		printf("ToA medido %lu ms fuera de %lu ms +/- %lu %%\r\n",
			   (unsigned long)medido, (unsigned long)esperado, (unsigned long)SX_TOA_TOL_PCT);
		Error_Handler();
	}
}

/* TX LoRa bloqueante con la configuración activa: la duración medida debe cuadrar con
 * el ToA calculado, lo que confirma que el chip aplicó SF, BW, CR y preámbulo */
static void SX_TxMedido(uint8_t* data, uint8_t len)
{
	lora_config_t c;

	SX_CHECK(SX1262_LoRa_GetConfig(&c));
	const uint32_t esperado = SX_ToA_ms(len, &c);
	const uint32_t t0 = HAL_GetTick();
	SX_CHECK(SX1262_LoRa_Transmit(data, len));
	const uint32_t medido = HAL_GetTick() - t0;

	printf("  TX SF%u, %3u bytes: %4lu ms (calculado %4lu ms)\r\n", c.spreading_factor, len,
		   (unsigned long)medido, (unsigned long)esperado);
	SX_CheckToA(medido, esperado);
}

/* DIO1 (PC14) tiene EXTI, pero sin HAL_GPIO_EXTI_Callback la ISR no hace nada: el test
 * sondea DIO1 y llama a SX1262_IRQ_Handler() igual que lo haría HAL_GPIO_EXTI_Callback() */
static bool SX_EsperarDio(uint32_t timeout_ms)
{
	const uint32_t t0 = HAL_GetTick();

	while (HAL_GPIO_ReadPin(SX_DIO_GPIO_Port, SX_DIO_Pin) == GPIO_PIN_RESET)
	{
		if ((HAL_GetTick() - t0) > timeout_ms)
		{
			return false;
		}
	}
	SX1262_IRQ_Handler();
	return true;
}

/* GetConfig debe devolver exactamente lo último aplicado, ya sin config_pending */
static void SX_CheckConfig(const lora_config_t* esp)
{
	lora_config_t c;

	SX_CHECK(SX1262_LoRa_GetConfig(&c));
	SX_ASSERT(c.frequency == esp->frequency && c.spreading_factor == esp->spreading_factor &&
			  c.bandwidth == esp->bandwidth && c.coding_rate == esp->coding_rate &&
			  c.tx_power == esp->tx_power && c.preamble_len == esp->preamble_len &&
			  c.iq_inverted == esp->iq_inverted && c.network_mode == esp->network_mode &&
			  c.lora_sync_word == esp->lora_sync_word && !c.config_pending);
}

static void SX_TestSuite(void)
{
	SX_TestConfig();
	HAL_Delay(2000);

	SX_TestModulacion();
	HAL_Delay(2000);

	SX_TestTransmitIT();
	HAL_Delay(2000);

	SX_TestAbort();
	HAL_Delay(2000);

	SX_TestRecepcion();
	HAL_Delay(2000);

	SX_TestFSK();
	HAL_Delay(2000);

	SX_TestSleep();
	HAL_Delay(2000);

	SX_TestPresets();
	HAL_Delay(2000);

	SX_TestErrores();
	HAL_Delay(2000);

	SX_TestDeInit();
	HAL_Delay(2000);

	SX_TestReInit();
	HAL_Delay(2000);
}

static void SX_TestPreInit(void)
{
	lora_config_t c;
	fsk_config_t  f = {0};
	bool          ocupado;
	int16_t       rssi;
	int8_t        snr;
	uint8_t       len;
	const uint8_t n = sizeof(msg) - 1U;

	/* -- Antes de Init: todo devuelve NOT_INITIALIZED sin tocar el bus.
	 *    SX1262_Wakeup() no se prueba: no comprueba el estado y escribiría en un puerto NULL -- */
	printf(COLOR_YELLOW "[PreInit]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_LoRa_ApplyConfig(&lora_cfg), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetConfig(&c), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, n), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_StartTransmitIT(msg, n), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetTransmitStatus(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_AbortTransmit(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_Receive(grande, sizeof(grande), &len, 10U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(grande, sizeof(grande), &len), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_AbortReceive(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetPacketStatus(&rssi, &snr), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetRSSI(&rssi), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetSNR(&snr), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_GetRSSIInst(&rssi), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetConfig(&f), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_Transmit(msg, n), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_StartTransmitIT(msg, n), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetTransmitStatus(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_AbortTransmit(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_Receive(grande, sizeof(grande), &len, 10U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetReceivedPacket(grande, sizeof(grande), &len), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_AbortReceive(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetRSSI(&rssi), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_SetSleep(SX126X_SLEEP_START_WARM), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_DeInit(), SX1262_NOT_INITIALIZED);
	SX_ASSERT(SX1262_GetLastIrqStatus() == 0U);

	/* -- Init con un parámetro NULL se rechaza sin inicializar nada -- */
	SX_EXPECT(SX1262_Init(NULL, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						  SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetConfig(&c), SX1262_NOT_INITIALIZED);
	printf(COLOR_GREEN "PreInit OK" COLOR_RESET "\r\n");
}

static void SX_TestConfig(void)
{
	fsk_config_t f;

	/* -- Init deja la configuración LoRa por defecto y el chip en LoRa: la caché FSK
	 *    tiene sus valores por defecto pero marcada como pendiente -- */
	printf(COLOR_YELLOW "[Config]" COLOR_RESET "\r\n");
	SX_CheckConfig(&lora_defecto);
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	SX_ASSERT(f.config_pending && f.bitrate == 50000U && f.sync_word_len == 2U &&
			  f.fsk_sync_word[0] == 0x12U && f.fsk_sync_word[1] == 0xADU);
	SX_TxMedido(msg, sizeof(msg) - 1U);

	/* -- Configuración del enlace: GetConfig la devuelve tal cual y el ToA cambia -- */
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_CheckConfig(&lora_cfg);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "Config OK" COLOR_RESET "\r\n");
}

static void SX_TestModulacion(void)
{
	static const struct { uint8_t sf; lora_signal_bandwidth_t bw; uint8_t len; } casos[] = {
		{  7, BW_250_KHZ, sizeof(msg) - 1U },
		{  9, BW_250_KHZ, sizeof(msg) - 1U },
		{ 11, BW_250_KHZ, sizeof(msg) - 1U },
		{ 12, BW_125_KHZ, sizeof(msg) - 1U },   /* Tsym 32.8 ms: LDRO activo */
		{  7, BW_500_KHZ, sizeof(grande)   },   /* Payload máximo: 255 bytes */
	};
	lora_config_t c = lora_cfg;

	/* -- Cada SF/BW da un ToA distinto: si el chip no aplicara la modulación,
	 *    la duración medida no cuadraría con la calculada -- */
	printf(COLOR_YELLOW "[Modulacion]" COLOR_RESET "\r\n");
	for (uint32_t k = 0; k < sizeof(casos) / sizeof(casos[0]); k++)
	{
		c.spreading_factor = casos[k].sf;
		c.bandwidth        = casos[k].bw;
		SX_CHECK(SX1262_LoRa_ApplyConfig(&c));
		SX_CheckConfig(&c);
		SX_TxMedido((casos[k].len == sizeof(grande)) ? grande : msg, casos[k].len);
	}
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	printf(COLOR_GREEN "Modulacion OK" COLOR_RESET "\r\n");
}

static void SX_TestTransmitIT(void)
{
	const uint8_t  n        = sizeof(msg) - 1U;
	const uint32_t esperado = SX_ToA_ms(n, &lora_cfg);
	bool ocupado;

	/* -- StartTransmitIT vuelve al instante, con el chip ya transmitiendo -- */
	printf(COLOR_YELLOW "[TransmitIT]" COLOR_RESET "\r\n");
	SX1262_LoRa_TxDoneFlag = 0;
	SX1262_LoRa_RxDoneFlag = 0;
	const uint32_t t0 = HAL_GetTick();
	SX_CHECK(SX1262_LoRa_StartTransmitIT(msg, n));
	SX_ASSERT((HAL_GetTick() - t0) < 10U);

	/* -- Con la TX en vuelo se rechaza todo lo que forzaría Standby sobre ella -- */
	SX_EXPECT(SX1262_LoRa_StartTransmitIT(msg, n), SX1262_TX_BUSY);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, n), SX1262_TX_BUSY);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_TX_BUSY);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_TX_BUSY);
	SX_ASSERT(SX1262_LoRa_TxDoneFlag == 0U);

	/* -- DIO1 sube al terminar: el IRQ marca la bandera de TX, no la de RX -- */
	SX_ASSERT(SX_EsperarDio(2U * esperado + 100U));
	const uint32_t medido = HAL_GetTick() - t0;
	SX_ASSERT(SX1262_LoRa_TxDoneFlag == 1U && SX1262_LoRa_RxDoneFlag == 0U);
	SX1262_LoRa_TxDoneFlag = 0;
	SX_CHECK(SX1262_LoRa_GetTransmitStatus());
	SX_ASSERT(HAL_GPIO_ReadPin(SX_DIO_GPIO_Port, SX_DIO_Pin) == GPIO_PIN_RESET);   /* IRQ limpio */
	printf("  TX IT: %lu ms (calculado %lu ms)\r\n", (unsigned long)medido, (unsigned long)esperado);
	SX_CheckToA(medido, esperado);

	/* -- Sin TX pendiente el registro IRQ está vacío: GetTransmitStatus da ERROR -- */
	SX_EXPECT(SX1262_LoRa_GetTransmitStatus(), SX1262_ERROR);
	printf(COLOR_GREEN "TransmitIT OK" COLOR_RESET "\r\n");
}

static void SX_TestAbort(void)
{
	const uint8_t  n        = 64U;
	const uint32_t esperado = SX_ToA_ms(n, &lora_cfg);   /* ~660 ms con SF11/BW250 */

	/* -- Abortar a mitad de paquete: DIO1 ya no sube aunque pase el ToA entero -- */
	printf(COLOR_YELLOW "[Abort]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_LoRa_StartTransmitIT(grande, n));
	HAL_Delay(50);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_DIO_GPIO_Port, SX_DIO_Pin) == GPIO_PIN_RESET);
	SX_CHECK(SX1262_LoRa_AbortTransmit());
	SX_ASSERT(!SX_EsperarDio(esperado + 200U));

	/* -- El semáforo de TX quedó libre: la siguiente TX funciona. Abortar sin TX es inocuo -- */
	SX_TxMedido(msg, sizeof(msg) - 1U);
	SX_CHECK(SX1262_LoRa_AbortTransmit());
	printf(COLOR_GREEN "Abort OK" COLOR_RESET "\r\n");
}

static void SX_TestRecepcion(void)
{
	int16_t rssi;
	uint8_t len;
	bool    ocupado;

	/* -- RX continua sin emisor (el receptor solo escucha): RSSI del ruido de fondo -- */
	printf(COLOR_YELLOW "[Recepcion]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_RX_BUSY);
	HAL_Delay(10);
	SX_CHECK(SX1262_GetRSSIInst(&rssi));
	printf("  RSSI instantaneo: %d dBm\r\n", rssi);
	SX_ASSERT(rssi >= SX_RSSI_MIN && rssi <= SX_RSSI_MAX);

	/* -- AbortReceive y una TX liberan la RX: se puede volver a armar sin RX_BUSY -- */
	SX_CHECK(SX1262_LoRa_AbortReceive());
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_TxMedido(msg, sizeof(msg) - 1U);
	SX_CHECK(SX1262_LoRa_StartReceiveIT());

	/* -- El CAD también cancela la RX continua -- */
	SX_CHECK(SX1262_LoRa_ChannelActivityDetection(&ocupado));
	printf("  CAD: canal %s\r\n", ocupado ? "ocupado" : "libre");
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_CHECK(SX1262_LoRa_AbortReceive());

	/* -- RX bloqueante sin emisor: vence el timeout del chip (bit TIMEOUT en el IRQ),
	 *    no el de software, que llega 100 ms después -- */
	const uint32_t t0 = HAL_GetTick();
	SX_EXPECT(SX1262_LoRa_Receive(grande, sizeof(grande), &len, SX_RX_TIMEOUT_MS), SX1262_TIMEOUT);
	const uint32_t medido = HAL_GetTick() - t0;
	printf("  RX bloqueante: TIMEOUT a los %lu ms, IRQ 0x%04X\r\n",
		   (unsigned long)medido, SX1262_GetLastIrqStatus());
	SX_ASSERT(medido >= SX_RX_TIMEOUT_MS - 5U && medido < SX_RX_TIMEOUT_MS + 100U);
	SX_ASSERT((SX1262_GetLastIrqStatus() & SX126X_IRQ_TIMEOUT) != 0U);
	printf(COLOR_GREEN "Recepcion OK" COLOR_RESET "\r\n");
}

static void SX_TestFSK(void)
{
	fsk_config_t f, g;
	int16_t      rssi;
	bool         ocupado;

	/* -- Con el chip en LoRa, las funciones FSK se rechazan -- */
	printf(COLOR_YELLOW "[FSK]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_FSK_Transmit(msg, sizeof(msg) - 1U), SX1262_ERROR);
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_ERROR);

	/* -- Paso a GFSK con bitrate lento: la caché FSK se aplica y la LoRa queda pendiente -- */
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	f.bitrate = SX_FSK_BITRATE;
	SX_CHECK(SX1262_FSK_ApplyConfig(&f));
	SX_CHECK(SX1262_FSK_GetConfig(&g));
	SX_ASSERT(!g.config_pending && g.bitrate == SX_FSK_BITRATE);

	lora_config_t c;
	SX_CHECK(SX1262_LoRa_GetConfig(&c));
	SX_ASSERT(c.config_pending);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, sizeof(msg) - 1U), SX1262_ERROR);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_ERROR);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_ERROR);

	/* -- TX FSK bloqueante en longitud variable: el ToA cuadra con el bitrate -- */
	uint32_t t0 = HAL_GetTick();
	SX_CHECK(SX1262_FSK_Transmit(msg, sizeof(msg) - 1U));
	uint32_t medido = HAL_GetTick() - t0;
	printf("  TX FSK %lu bps: %lu ms (calculado %lu ms)\r\n", (unsigned long)f.bitrate,
		   (unsigned long)medido, (unsigned long)SX_FskToA_ms(sizeof(msg) - 1U, &f));
	SX_CheckToA(medido, SX_FskToA_ms(sizeof(msg) - 1U, &f));

	/* -- TX FSK por IT: misma bandera TxDone que LoRa -- */
	SX1262_LoRa_TxDoneFlag = 0;
	SX_CHECK(SX1262_FSK_StartTransmitIT(msg, sizeof(msg) - 1U));
	SX_EXPECT(SX1262_FSK_StartTransmitIT(msg, sizeof(msg) - 1U), SX1262_TX_BUSY);
	SX_ASSERT(SX_EsperarDio(500U) && SX1262_LoRa_TxDoneFlag == 1U);
	SX1262_LoRa_TxDoneFlag = 0;
	SX_CHECK(SX1262_FSK_GetTransmitStatus());

	/* -- Longitud fija: solo se acepta exactamente payload_len bytes -- */
	f.fixed_length = true;
	f.payload_len  = SX_FSK_FIJO_LEN;
	SX_CHECK(SX1262_FSK_ApplyConfig(&f));
	SX_EXPECT(SX1262_FSK_Transmit(msg, SX_FSK_FIJO_LEN - 1U), SX1262_INVALID_PARAM);
	t0 = HAL_GetTick();
	SX_CHECK(SX1262_FSK_Transmit(msg, SX_FSK_FIJO_LEN));
	medido = HAL_GetTick() - t0;
	printf("  TX FSK fija %u bytes: %lu ms (calculado %lu ms)\r\n", SX_FSK_FIJO_LEN,
		   (unsigned long)medido, (unsigned long)SX_FskToA_ms(SX_FSK_FIJO_LEN, &f));
	SX_CheckToA(medido, SX_FskToA_ms(SX_FSK_FIJO_LEN, &f));

	/* -- RX FSK continua: RSSI instantáneo y abortar -- */
	SX_CHECK(SX1262_FSK_StartReceiveIT());
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_RX_BUSY);
	HAL_Delay(10);
	SX_CHECK(SX1262_GetRSSIInst(&rssi));
	printf("  RSSI instantaneo FSK: %d dBm\r\n", rssi);
	SX_ASSERT(rssi >= SX_RSSI_MIN && rssi <= SX_RSSI_MAX);
	SX_CHECK(SX1262_FSK_AbortReceive());

	/* -- Vuelta a LoRa: FSK se rechaza de nuevo y la configuración LoRa es la de antes -- */
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_EXPECT(SX1262_FSK_Transmit(msg, SX_FSK_FIJO_LEN), SX1262_ERROR);
	SX_CheckConfig(&lora_cfg);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "FSK OK" COLOR_RESET "\r\n");
}

static void SX_TestSleep(void)
{
	/* -- Sleep warm: BUSY queda en alto y cualquier comando vence el timeout de BUSY
	 *    (SX1262_MAX_BUSY_TIMEOUT) sin despertar al chip -- */
	printf(COLOR_YELLOW "[Sleep]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_SetSleep(SX126X_SLEEP_START_WARM));
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, sizeof(msg) - 1U), SX1262_TIMEOUT);

	/* -- Wakeup: BUSY baja y la configuración se conservó (el ToA sigue siendo el de SF11) -- */
	SX_CHECK(SX1262_Wakeup());
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_RESET);
	SX_CheckConfig(&lora_cfg);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "Sleep OK" COLOR_RESET "\r\n");
}

static void SX_TestPresets(void)
{
	static const struct { const lora_config_t* cfg; const char* nombre; } presets[] = {
		{ &LongSlow,   "LongSlow"   }, { &LongFast,   "LongFast"   },
		{ &MediumSlow, "MediumSlow" }, { &MediumFast, "MediumFast" },
		{ &ShortSlow,  "ShortSlow"  }, { &ShortFast,  "ShortFast"  },
	};

	/* -- Presets Meshtastic US: canal 0 (906.875 MHz) y sync word 0x2B. Los presets llevan
	 *    config_pending = true; tras aplicarlos GetConfig debe devolverlo en false -- */
	printf(COLOR_YELLOW "[Presets]" COLOR_RESET "\r\n");
	for (uint32_t k = 0; k < sizeof(presets) / sizeof(presets[0]); k++)
	{
		const lora_config_t* p = presets[k].cfg;

		SX_ASSERT(p->frequency == MESHTASTIC_US_CH0_FREQ && p->network_mode == LORA_NETWORK_MESHTASTIC);
		SX_CHECK(SX1262_LoRa_ApplyConfig(p));
		SX_CheckConfig(p);
		printf("  %-10s SF%u\r\n", presets[k].nombre, p->spreading_factor);
	}

	/* -- Un paquete con ShortFast, el preset más rápido -- */
	SX_CHECK(SX1262_LoRa_ApplyConfig(&ShortFast));
	SX_TxMedido(msg, sizeof(msg) - 1U);
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	printf(COLOR_GREEN "Presets OK" COLOR_RESET "\r\n");
}

static void SX_TestErrores(void)
{
	fsk_config_t f;
	uint8_t      len;

	/* -- Punteros NULL y longitudes 0 -- */
	printf(COLOR_YELLOW "[Errores]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_LoRa_ApplyConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Transmit(NULL, 5U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, 0U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_StartTransmitIT(NULL, 5U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_StartTransmitIT(msg, 0U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(NULL, sizeof(grande), &len, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(grande, 0U, &len, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(grande, sizeof(grande), NULL, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(NULL, sizeof(grande), &len), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetPacketStatus(NULL, NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetRSSI(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetSNR(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_GetRSSIInst(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_ApplyConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_GetConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_GetRSSI(NULL), SX1262_INVALID_PARAM);

	/* -- Configuración FSK inválida: se rechaza sin sacar al chip de LoRa -- */
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	f.bitrate = 0U;
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_INVALID_PARAM);
	f.bitrate       = SX_FSK_BITRATE;
	f.sync_word_len = 9U;
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_INVALID_PARAM);
	SX_CheckConfig(&lora_cfg);

	/* -- Init con handle o puerto NULL: se rechaza antes de tocar el estado,
	 *    el driver sigue inicializado y con la misma configuración -- */
	SX_EXPECT(SX1262_Init(NULL, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						  SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, NULL, SX_BUSY_Pin,
						  SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin), SX1262_INVALID_PARAM);
	SX_CheckConfig(&lora_cfg);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "Errores OK" COLOR_RESET "\r\n");
}

static void SX_TestDeInit(void)
{
	lora_config_t c;
	bool          ocupado;

	/* -- DeInit con una TX larga en vuelo la cancela: DIO1 no sube, el chip queda en Sleep cold
	 *    (BUSY alto), sin banderas, y el driver rechaza todo con NOT_INITIALIZED -- */
	printf(COLOR_YELLOW "[DeInit]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_LoRa_StartTransmitIT(grande, 64U));
	HAL_Delay(50);
	SX_CHECK(SX1262_DeInit());
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_ASSERT(!SX_EsperarDio(SX_ToA_ms(64U, &lora_cfg) + 200U));
	SX_ASSERT(SX1262_LoRa_RxDoneFlag == 0U && SX1262_LoRa_TxDoneFlag == 0U && SX1262_GetLastIrqStatus() == 0U);
	SX_EXPECT(SX1262_DeInit(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetConfig(&c), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_Transmit(msg, sizeof(msg) - 1U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_StartTransmitIT(msg, sizeof(msg) - 1U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_NOT_INITIALIZED);

	/* -- Init lo recupera con la configuración por defecto y sin TX_BUSY heredado -- */
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "DeInit OK" COLOR_RESET "\r\n");
}

static void SX_TestReInit(void)
{
	fsk_config_t f;

	/* -- Init sobre un driver ya inicializado: reset por RST y vuelta a los valores por
	 *    defecto, también en la caché FSK (el test FSK la dejó a SX_FSK_BITRATE) -- */
	printf(COLOR_YELLOW "[ReInit]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	SX_ASSERT(f.config_pending && f.bitrate == 50000U && !f.fixed_length);

	/* -- Sleep cold pierde la configuración del chip (incluido DIO2 como RF switch, que
	 *    solo fija Init): la forma de recuperarlo es un Init completo -- */
	SX_CHECK(SX1262_SetSleep(SX126X_SLEEP_START_COLD));
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);
	SX_TxMedido(msg, sizeof(msg) - 1U);
	printf(COLOR_GREEN "Re-Init OK" COLOR_RESET "\r\n");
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
  /* Si la UART aún no está inicializada, HAL_UART_Transmit devuelve BUSY sin bloquear */
  printf(COLOR_BOLD COLOR_RED "\r\nERROR: prueba fallida" COLOR_RESET "\r\n");
  HAL_GPIO_WritePin(LED_PORT, LED_VERDE, GPIO_PIN_RESET);
  while (1)
  {
	  HAL_GPIO_TogglePin(LED_PORT, LED_ROJO);
	  HAL_Delay(200);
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
