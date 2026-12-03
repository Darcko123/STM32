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

/* -- Enlace de demostración: debe coincidir con SX1262_Transmiter -- */
#define SX_PERIODO_TX_MS    5000U         /**< El transmisor envía un paquete cada 5 s */
#define SX_ESPERA_MS        (2U * SX_PERIODO_TX_MS + 1000U)   /**< Admite perder un paquete */
#define SX_INTENTOS         12U           /**< Paquetes ajenos/erróneos tolerados antes de fallar: la suite
                                               del transmisor emite hasta ~9 con la config del enlace */

/* -- Tolerancias de la batería de pruebas (ajustables) -- */
#define SX_PERIODO_TOL_PCT  5U            /**< Periodo medido frente al nominal (HSI de ambas placas) */
#define SX_RX_TIMEOUT_MS    200U          /**< Timeout de la RX FSK bloqueante sin emisor */
#define SX_RSSI_MIN         (-150)        /**< RSSI instantáneo admisible sin emisor [dBm] */
#define SX_RSSI_MAX         (-40)
#define SX_RSSI_PKT_MIN     (-135)        /**< RSSI de un paquete del enlace [dBm] */
#define SX_RSSI_PKT_MAX     (-5)
#define SX_SNR_MIN          (-20)         /**< SNR de un paquete del enlace [dB] (SF11 llega a -17.5) */
#define SX_SNR_MAX          (20)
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
/* -- Configuración del enlace de demostración (idéntica en el transmisor) -- */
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

/* Formato de los paquetes del enlace: "Prueba LoRa SX1262 [n]". Durante su propia suite
 * el transmisor envía también "Prueba LoRa SX1262" sin contador: esos se ignoran */
static const char prefijo[] = "Prueba LoRa SX1262 [";

static uint8_t  rx_buf[256];        /**< 255 bytes de payload + terminador para imprimir */
static uint8_t  rx_len;
static uint32_t periodo_ms = SX_PERIODO_TX_MS;   /**< Periodo real medido en [RecepcionIT] */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint32_t SX_ToA_ms(uint8_t len, const lora_config_t* c);
static bool SX_EsperarDio(uint32_t timeout_ms);
static void SX_CheckConfig(const lora_config_t* esp);
static bool SX_ParsearEnlace(uint32_t* n);
static bool SX_Procesar(SX1262_Status_t st, uint32_t* n);
static void SX_RecibirBloqueante(uint32_t* n);
static uint32_t SX_RecibirIT(uint32_t* n);
static void SX_CheckTelemetria(void);
static void SX_TestSuite(void);
static void SX_TestPreInit(void);
static void SX_TestConfig(void);
static void SX_TestRecepcion(void);
static void SX_TestBufferPequeno(void);
static void SX_TestRecepcionIT(void);
static void SX_TestCAD(void);
static void SX_TestFiltros(void);
static void SX_TestFSK(void);
static void SX_TestSleep(void);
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
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "SX1262 RECEPTOR TEST" COLOR_RESET "\r\n");
  printf("Requiere SX1262_Transmiter encendido (puede estar aun en su propia suite)\r\n");
  SX_TestPreInit();

  SX_CHECK(SX1262_Init(&hspi1,
                       SX_NSS_GPIO_Port,  SX_NSS_Pin,
                       SX_BUSY_GPIO_Port, SX_BUSY_Pin,
                       SX_DIO_GPIO_Port,  SX_DIO_Pin,
                       SX_RST_GPIO_Port,  SX_RST_Pin));
  HAL_GPIO_WritePin(LED_PORT, LED_VERDE, GPIO_PIN_SET);

  /* -- La suite se ejecuta una sola vez: depende del ritmo del transmisor (un paquete
   *    cada 5 s), así que tarda alrededor de un minuto y medio -- */
  SX_TestSuite();
  printf(COLOR_BOLD COLOR_GREEN "Todas las pruebas OK" COLOR_RESET "\r\n");

  /* -- Enlace de demostración: RX continua por IT, cada paquete con RSSI/SNR y perdidos -- */
  printf(COLOR_YELLOW "[Enlace]" COLOR_RESET " 915 MHz SF11 BW250 CR4/5, red publica\r\n");
  SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
  SX1262_LoRa_RxDoneFlag = 0;
  SX_CHECK(SX1262_LoRa_StartReceiveIT());
  uint32_t ultimo = 0, perdidos = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  /* DIO1 (PC14) sin HAL_GPIO_EXTI_Callback: se sondea y se llama al manejador como haría la ISR */
	  if (HAL_GPIO_ReadPin(SX_DIO_GPIO_Port, SX_DIO_Pin) == GPIO_PIN_SET)
	  {
		  SX1262_IRQ_Handler();
	  }

	  if (SX1262_LoRa_RxDoneFlag)
	  {
		  SX1262_LoRa_RxDoneFlag = 0;
		  SX1262_Status_t st = SX1262_LoRa_GetReceivedPacket(rx_buf, sizeof(rx_buf) - 1U, &rx_len);
		  uint32_t n;

		  if (st == SX1262_OK && SX_ParsearEnlace(&n))
		  {
			  int16_t rssi = 0;
			  int8_t  snr  = 0;

			  /* Un contador menor indica que el transmisor se reinició */
			  if (ultimo != 0U && n > ultimo + 1U)
			  {
				  perdidos += n - ultimo - 1U;
			  }
			  ultimo = n;
			  (void)SX1262_LoRa_GetPacketStatus(&rssi, &snr);
			  printf("RX %s | RSSI %d dBm | SNR %d dB | perdidos %lu\r\n",
					 (const char*)rx_buf, rssi, snr, (unsigned long)perdidos);
			  HAL_GPIO_TogglePin(LED_PORT, LED_VERDE);
		  }
		  else if (st == SX1262_OK)
		  {
			  printf("RX ajeno, %u bytes\r\n", rx_len);
		  }
		  else if (st != SX1262_RX_NO_PACKET)
		  {
			  /* CRC o header erróneo: no es fatal, la RX continua sigue armada */
			  printf(COLOR_RED "RX estado %d, IRQ 0x%04X" COLOR_RESET "\r\n", (int)st, SX1262_GetLastIrqStatus());
		  }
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

/* rx_buf/rx_len tienen la forma exacta "Prueba LoRa SX1262 [n]"? Deja rx_buf terminado en 0 */
static bool SX_ParsearEnlace(uint32_t* n)
{
	const uint8_t lp = sizeof(prefijo) - 1U;

	rx_buf[rx_len] = 0U;
	if (rx_len < lp + 2U || memcmp(rx_buf, prefijo, lp) != 0 || rx_buf[rx_len - 1U] != ']')
	{
		return false;
	}

	*n = 0;
	for (uint8_t k = lp; k < rx_len - 1U; k++)
	{
		if (rx_buf[k] < '0' || rx_buf[k] > '9')
		{
			return false;
		}
		*n = *n * 10U + (uint32_t)(rx_buf[k] - '0');
	}
	return true;
}

/* true si llegó un paquete válido del enlace. Paquetes ajenos (la suite del transmisor),
 * CRC/header erróneos (su paquete abortado) o flancos espurios se toleran; el resto falla */
static bool SX_Procesar(SX1262_Status_t st, uint32_t* n)
{
	switch (st)
	{
		case SX1262_OK:
			if (SX_ParsearEnlace(n))
			{
				SX_ASSERT((SX1262_GetLastIrqStatus() & SX126X_IRQ_RX_DONE) != 0U);
				printf("  RX \"%s\" (%u bytes)\r\n", (const char*)rx_buf, rx_len);
				return true;
			}
			printf("  Ignorado: %u bytes que no son del enlace\r\n", rx_len);
			return false;

		case SX1262_ERROR:
			printf("  Ignorado: paquete con error, IRQ 0x%04X\r\n", SX1262_GetLastIrqStatus());
			return false;

		case SX1262_RX_NO_PACKET:
			return false;

		default:
			printf("Estado de RX inesperado: %d\r\n", (int)st);
			Error_Handler();
			return false;
	}
}

/* Espera un paquete del enlace con la RX bloqueante */
static void SX_RecibirBloqueante(uint32_t* n)
{
	for (uint32_t k = 0; ; k++)
	{
		SX_ASSERT(k < SX_INTENTOS);
		if (SX_Procesar(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_ESPERA_MS), n))
		{
			return;
		}
	}
}

/* Espera un paquete del enlace con la RX continua ya armada; devuelve el tick de DIO1 */
static uint32_t SX_RecibirIT(uint32_t* n)
{
	for (uint32_t k = 0; ; k++)
	{
		SX_ASSERT(k < SX_INTENTOS);
		SX1262_LoRa_RxDoneFlag = 0;
		SX_ASSERT(SX_EsperarDio(SX_ESPERA_MS));
		const uint32_t t = HAL_GetTick();

		/* Sin TX en curso, el IRQ marca la bandera de RX, no la de TX */
		SX_ASSERT(SX1262_LoRa_RxDoneFlag == 1U && SX1262_LoRa_TxDoneFlag == 0U);
		SX1262_LoRa_RxDoneFlag = 0;
		if (SX_Procesar(SX1262_LoRa_GetReceivedPacket(rx_buf, sizeof(rx_buf) - 1U, &rx_len), n))
		{
			return t;
		}
	}
}

/* RSSI/SNR del último paquete: en rango, y GetRSSI/GetSNR coinciden con GetPacketStatus */
static void SX_CheckTelemetria(void)
{
	int16_t rssi, rssi2;
	int8_t  snr, snr2;

	SX_CHECK(SX1262_LoRa_GetPacketStatus(&rssi, &snr));
	SX_CHECK(SX1262_LoRa_GetRSSI(&rssi2));
	SX_CHECK(SX1262_LoRa_GetSNR(&snr2));
	printf("  RSSI %d dBm, SNR %d dB\r\n", rssi, snr);
	SX_ASSERT(rssi == rssi2 && snr == snr2);
	SX_ASSERT(rssi >= SX_RSSI_PKT_MIN && rssi <= SX_RSSI_PKT_MAX);
	SX_ASSERT(snr >= SX_SNR_MIN && snr <= SX_SNR_MAX);

	/* Cualquiera de los dos punteros puede ser NULL */
	SX_CHECK(SX1262_LoRa_GetPacketStatus(&rssi2, NULL));
	SX_CHECK(SX1262_LoRa_GetPacketStatus(NULL, &snr2));
	SX_ASSERT(rssi == rssi2 && snr == snr2);
}

static void SX_TestSuite(void)
{
	SX_TestConfig();
	HAL_Delay(2000);

	SX_TestRecepcion();
	HAL_Delay(2000);

	SX_TestBufferPequeno();
	HAL_Delay(2000);

	SX_TestRecepcionIT();
	HAL_Delay(2000);

	SX_TestCAD();
	HAL_Delay(2000);

	SX_TestFiltros();
	HAL_Delay(2000);

	SX_TestFSK();
	HAL_Delay(2000);

	SX_TestSleep();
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

	/* -- Antes de Init: todo devuelve NOT_INITIALIZED sin tocar el bus.
	 *    SX1262_Wakeup() no se prueba: no comprueba el estado y escribiría en un puerto NULL -- */
	printf(COLOR_YELLOW "[PreInit]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_LoRa_ApplyConfig(&lora_cfg), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetConfig(&c), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, 10U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(rx_buf, sizeof(rx_buf) - 1U, &rx_len), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_AbortReceive(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetPacketStatus(&rssi, &snr), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetRSSI(&rssi), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetSNR(&snr), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_GetRSSIInst(&rssi), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetConfig(&f), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, 10U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_FSK_GetReceivedPacket(rx_buf, sizeof(rx_buf) - 1U, &rx_len), SX1262_NOT_INITIALIZED);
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
	SX_ASSERT(f.config_pending && f.bitrate == 50000U && f.sync_word_len == 2U);

	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_CheckConfig(&lora_cfg);
	printf(COLOR_GREEN "Config OK" COLOR_RESET "\r\n");
}

static void SX_TestRecepcion(void)
{
	uint32_t n;

	/* -- RX bloqueante: llega un paquete del enlace con su formato exacto, el IRQ
	 *    marca RX_DONE sin CRC_ERR y la telemetría es coherente -- */
	printf(COLOR_YELLOW "[Recepcion]" COLOR_RESET "\r\n");
	SX_RecibirBloqueante(&n);
	SX_ASSERT((SX1262_GetLastIrqStatus() & (SX126X_IRQ_CRC_ERR | SX126X_IRQ_HEADER_ERR)) == 0U);
	SX_CheckTelemetria();
	printf(COLOR_GREEN "Recepcion OK" COLOR_RESET "\r\n");
}

static void SX_TestBufferPequeno(void)
{
	uint8_t chico[8];

	/* -- Un buffer menor que el paquete: RX_BUFFER_TOO_SMALL, *length trae el tamaño
	 *    real y el buffer no se toca (ni siquiera los 5 bytes que caben) -- */
	printf(COLOR_YELLOW "[BufferPequeno]" COLOR_RESET "\r\n");
	memset(chico, 0xA5, sizeof(chico));
	for (uint32_t k = 0; ; k++)
	{
		SX_ASSERT(k < SX_INTENTOS);
		rx_len = 0;
		SX1262_Status_t st = SX1262_LoRa_Receive(chico, 5U, &rx_len, SX_ESPERA_MS);
		if (st == SX1262_RX_BUFFER_TOO_SMALL)
		{
			break;
		}
		SX_ASSERT(st == SX1262_ERROR || st == SX1262_RX_NO_PACKET);   /* CRC/espurio: reintentar */
	}
	printf("  Paquete de %u bytes rechazado con buffer de 5\r\n", rx_len);
	SX_ASSERT(rx_len > 5U);
	for (uint32_t k = 0; k < sizeof(chico); k++)
	{
		SX_ASSERT(chico[k] == 0xA5U);
	}
	printf(COLOR_GREEN "BufferPequeno OK" COLOR_RESET "\r\n");
}

static void SX_TestRecepcionIT(void)
{
	uint32_t n1, n2;

	/* -- RX continua por IT: StartReceiveIT vuelve al instante y no admite un segundo arme -- */
	printf(COLOR_YELLOW "[RecepcionIT]" COLOR_RESET "\r\n");
	SX1262_LoRa_TxDoneFlag = 0;
	const uint32_t t0 = HAL_GetTick();
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_ASSERT((HAL_GetTick() - t0) < 10U);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_RX_BUSY);

	/* -- Dos paquetes seguidos sin rearmar: el chip sigue en RX tras cada RxDone.
	 *    El periodo medido debe ser el del transmisor -- */
	const uint32_t t1 = SX_RecibirIT(&n1);
	SX_CheckTelemetria();
	const uint32_t t2 = SX_RecibirIT(&n2);
	SX_ASSERT(n2 > n1);
	periodo_ms = (t2 - t1) / (n2 - n1);
	printf("  Paquetes %lu -> %lu, periodo %lu ms (nominal %lu ms)\r\n", (unsigned long)n1,
		   (unsigned long)n2, (unsigned long)periodo_ms, (unsigned long)SX_PERIODO_TX_MS);
	SX_ASSERT(periodo_ms * 100U >= SX_PERIODO_TX_MS * (100U - SX_PERIODO_TOL_PCT) &&
			  periodo_ms * 100U <= SX_PERIODO_TX_MS * (100U + SX_PERIODO_TOL_PCT));

	/* -- AbortReceive libera la RX: se puede volver a armar sin RX_BUSY -- */
	SX_CHECK(SX1262_LoRa_AbortReceive());
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_CHECK(SX1262_LoRa_AbortReceive());
	printf(COLOR_GREEN "RecepcionIT OK" COLOR_RESET "\r\n");
}

static void SX_TestCAD(void)
{
	uint32_t n;
	bool     ocupado;

	/* -- Justo después de un paquete el canal está libre durante casi todo el periodo -- */
	printf(COLOR_YELLOW "[CAD]" COLOR_RESET "\r\n");
	SX_RecibirBloqueante(&n);
	const uint32_t t_rx = HAL_GetTick();
	const uint32_t toa  = SX_ToA_ms(rx_len, &lora_cfg);
	SX_CHECK(SX1262_LoRa_ChannelActivityDetection(&ocupado));
	printf("  Tras el paquete %lu: canal %s\r\n", (unsigned long)n, ocupado ? "ocupado" : "libre");
	SX_ASSERT(!ocupado);

	/* -- A mitad del siguiente paquete (periodo medido en [RecepcionIT], ToA calculado)
	 *    el CAD debe detectar actividad. Margen de +/- ToA/2 (~170 ms) frente a la deriva -- */
	while ((HAL_GetTick() - t_rx) < periodo_ms - toa / 2U)
	{
	}
	SX_CHECK(SX1262_LoRa_ChannelActivityDetection(&ocupado));
	printf("  A mitad del paquete %lu (ToA %lu ms): canal %s\r\n", (unsigned long)(n + 1U),
		   (unsigned long)toa, ocupado ? "ocupado" : "libre");
	SX_ASSERT(ocupado);

	/* -- El CAD deja el chip en Standby y no marca recepción -- */
	SX_ASSERT(SX1262_LoRa_RxDoneFlag == 0U);
	printf(COLOR_GREEN "CAD OK" COLOR_RESET "\r\n");
}

static void SX_TestFiltros(void)
{
	lora_config_t c = lora_cfg;

	/* -- Con otro sync word u otro SF el chip descarta los paquetes del enlace:
	 *    durante un periodo entero no llega nada (TIMEOUT) -- */
	printf(COLOR_YELLOW "[Filtros]" COLOR_RESET "\r\n");
	c.network_mode = LORA_NETWORK_PRIVATE;
	SX_CHECK(SX1262_LoRa_ApplyConfig(&c));
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_PERIODO_TX_MS + 1000U), SX1262_TIMEOUT);
	printf("  Sync word 0x12: nada recibido\r\n");

	c = lora_cfg;
	c.spreading_factor = 10;
	SX_CHECK(SX1262_LoRa_ApplyConfig(&c));
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_PERIODO_TX_MS + 1000U), SX1262_TIMEOUT);
	printf("  SF10: nada recibido\r\n");

	/* -- Con la configuración del enlace vuelve a llegar -- */
	uint32_t n;
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_RecibirBloqueante(&n);
	printf(COLOR_GREEN "Filtros OK" COLOR_RESET "\r\n");
}

static void SX_TestFSK(void)
{
	fsk_config_t f, g;
	int16_t      rssi;
	bool         ocupado;

	/* -- Con el chip en LoRa, las funciones FSK se rechazan -- */
	printf(COLOR_YELLOW "[FSK]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_FSK_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_RX_TIMEOUT_MS), SX1262_ERROR);
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_ERROR);

	/* -- Paso a GFSK con la caché por defecto: LoRa queda pendiente y se rechaza -- */
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	SX_CHECK(SX1262_FSK_ApplyConfig(&f));
	SX_CHECK(SX1262_FSK_GetConfig(&g));
	SX_ASSERT(!g.config_pending && g.bitrate == f.bitrate);

	lora_config_t c;
	SX_CHECK(SX1262_LoRa_GetConfig(&c));
	SX_ASSERT(c.config_pending);
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_RX_TIMEOUT_MS), SX1262_ERROR);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_ERROR);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_ERROR);

	/* -- RX FSK bloqueante sin emisor FSK: vence el timeout del chip (bit TIMEOUT),
	 *    no el de software, que llega 100 ms después -- */
	const uint32_t t0 = HAL_GetTick();
	SX_EXPECT(SX1262_FSK_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, SX_RX_TIMEOUT_MS), SX1262_TIMEOUT);
	const uint32_t medido = HAL_GetTick() - t0;
	printf("  RX FSK: TIMEOUT a los %lu ms, IRQ 0x%04X\r\n", (unsigned long)medido, SX1262_GetLastIrqStatus());
	SX_ASSERT(medido >= SX_RX_TIMEOUT_MS - 5U && medido < SX_RX_TIMEOUT_MS + 100U);
	SX_ASSERT((SX1262_GetLastIrqStatus() & SX126X_IRQ_TIMEOUT) != 0U);

	/* -- RX FSK continua: RSSI instantáneo del ruido y abortar -- */
	SX_CHECK(SX1262_FSK_StartReceiveIT());
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_RX_BUSY);
	HAL_Delay(10);
	SX_CHECK(SX1262_GetRSSIInst(&rssi));
	printf("  RSSI instantaneo FSK: %d dBm\r\n", rssi);
	SX_ASSERT(rssi >= SX_RSSI_MIN && rssi <= SX_RSSI_MAX);
	SX_CHECK(SX1262_FSK_AbortReceive());

	/* -- Vuelta a LoRa: FSK se rechaza de nuevo y la configuración LoRa es la de antes -- */
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_EXPECT(SX1262_FSK_StartReceiveIT(), SX1262_ERROR);
	SX_CheckConfig(&lora_cfg);
	printf(COLOR_GREEN "FSK OK" COLOR_RESET "\r\n");
}

static void SX_TestSleep(void)
{
	uint32_t n;

	/* -- Sleep warm: BUSY queda en alto y cualquier comando vence el timeout de BUSY
	 *    (SX1262_MAX_BUSY_TIMEOUT) sin despertar al chip -- */
	printf(COLOR_YELLOW "[Sleep]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_SetSleep(SX126X_SLEEP_START_WARM));
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_TIMEOUT);

	/* -- Wakeup: BUSY baja y la configuración se conservó: vuelve a recibir el enlace -- */
	SX_CHECK(SX1262_Wakeup());
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_RESET);
	SX_CheckConfig(&lora_cfg);
	SX_RecibirBloqueante(&n);
	printf(COLOR_GREEN "Sleep OK" COLOR_RESET "\r\n");
}

static void SX_TestErrores(void)
{
	fsk_config_t f;

	/* -- Punteros NULL y capacidad 0 -- */
	printf(COLOR_YELLOW "[Errores]" COLOR_RESET "\r\n");
	SX_EXPECT(SX1262_LoRa_ApplyConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(NULL, sizeof(rx_buf) - 1U, &rx_len, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, 0U, &rx_len, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, NULL, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(NULL, sizeof(rx_buf) - 1U, &rx_len), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(rx_buf, 0U, &rx_len), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetReceivedPacket(rx_buf, sizeof(rx_buf) - 1U, NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetPacketStatus(NULL, NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetRSSI(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_LoRa_GetSNR(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_GetRSSIInst(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_Receive(NULL, sizeof(rx_buf) - 1U, &rx_len, 10U), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_GetReceivedPacket(rx_buf, 0U, &rx_len), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_ApplyConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_GetConfig(NULL), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_FSK_GetRSSI(NULL), SX1262_INVALID_PARAM);

	/* -- Configuración FSK inválida: se rechaza sin sacar al chip de LoRa -- */
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	f.bitrate = 0U;
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_INVALID_PARAM);
	f.bitrate       = 50000U;
	f.sync_word_len = 9U;
	SX_EXPECT(SX1262_FSK_ApplyConfig(&f), SX1262_INVALID_PARAM);
	SX_CheckConfig(&lora_cfg);

	/* -- Init con handle o puerto NULL: se rechaza antes de tocar el estado,
	 *    el driver sigue inicializado y con la misma configuración -- */
	SX_EXPECT(SX1262_Init(NULL, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						  SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin), SX1262_INVALID_PARAM);
	SX_EXPECT(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						  NULL, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin), SX1262_INVALID_PARAM);
	SX_CheckConfig(&lora_cfg);
	printf(COLOR_GREEN "Errores OK" COLOR_RESET "\r\n");
}

static void SX_TestDeInit(void)
{
	lora_config_t c;
	bool          ocupado;

	/* -- DeInit con la RX continua armada la cancela: el chip queda en Sleep cold (BUSY alto),
	 *    sin IRQ pendiente ni banderas, y el driver rechaza todo con NOT_INITIALIZED -- */
	printf(COLOR_YELLOW "[DeInit]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_CHECK(SX1262_DeInit());
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_DIO_GPIO_Port, SX_DIO_Pin) == GPIO_PIN_RESET);
	SX_ASSERT(SX1262_LoRa_RxDoneFlag == 0U && SX1262_LoRa_TxDoneFlag == 0U && SX1262_GetLastIrqStatus() == 0U);
	SX_EXPECT(SX1262_DeInit(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_GetConfig(&c), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_StartReceiveIT(), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_Receive(rx_buf, sizeof(rx_buf) - 1U, &rx_len, 10U), SX1262_NOT_INITIALIZED);
	SX_EXPECT(SX1262_LoRa_ChannelActivityDetection(&ocupado), SX1262_NOT_INITIALIZED);

	/* -- Init lo recupera con la configuración por defecto y sin RX_BUSY heredado -- */
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);
	SX_CHECK(SX1262_LoRa_StartReceiveIT());
	SX_CHECK(SX1262_LoRa_AbortReceive());
	printf(COLOR_GREEN "DeInit OK" COLOR_RESET "\r\n");
}

static void SX_TestReInit(void)
{
	fsk_config_t f;
	uint32_t     n;

	/* -- Init sobre un driver ya inicializado: reset por RST y vuelta a los valores
	 *    por defecto, también en la caché FSK -- */
	printf(COLOR_YELLOW "[ReInit]" COLOR_RESET "\r\n");
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);
	SX_CHECK(SX1262_FSK_GetConfig(&f));
	SX_ASSERT(f.config_pending && f.bitrate == 50000U);

	/* -- Sleep cold pierde la configuración del chip: se recupera con un Init completo -- */
	SX_CHECK(SX1262_SetSleep(SX126X_SLEEP_START_COLD));
	HAL_Delay(2);
	SX_ASSERT(HAL_GPIO_ReadPin(SX_BUSY_GPIO_Port, SX_BUSY_Pin) == GPIO_PIN_SET);
	SX_CHECK(SX1262_Init(&hspi1, SX_NSS_GPIO_Port, SX_NSS_Pin, SX_BUSY_GPIO_Port, SX_BUSY_Pin,
						 SX_DIO_GPIO_Port, SX_DIO_Pin, SX_RST_GPIO_Port, SX_RST_Pin));
	SX_CheckConfig(&lora_defecto);

	/* -- Tras reaplicar el enlace se recibe de nuevo -- */
	SX_CHECK(SX1262_LoRa_ApplyConfig(&lora_cfg));
	SX_RecibirBloqueante(&n);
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
