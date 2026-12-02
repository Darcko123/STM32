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
#include "CME6005.h"
#include "ANSII_Codes.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* -- Pulsos simulados: duraciones nominales WWVB (las pruebas de decodificación inyectan los
 *    flancos llamando a los callbacks con el EXTI deshabilitado; no necesitan señal) -- */
#define CME_SIM_CERO_MS     200U
#define CME_SIM_UNO_MS      500U
#define CME_SIM_MARCA_MS    800U
#define CME_SIM_RUIDO_MS    30U        /**< < CME6005_PULSE_MIN_MS: la librería debe tomarlo como ruido */

/* -- Recepción real -- */
#define CME_PRUEBA_SENAL    1          /**< 0 = omitir la prueba con señal real (sin cobertura WWVB) */
#define CME_TIMEOUT_MS      (15U * 60U * 1000U)  /**< Máximo para recibir cada trama real; la señal
                                                      llega mejor de noche, subir si cuesta */
#define CME_PUNTO_MS        5000U      /**< Sin pulsos durante este tiempo se imprime '.' (vivo) */

#define CME_MARCA           2U         /**< Valor de un marcador en el arreglo de bits simulado */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define CME_CHECK(x)  do { if ((x) != CME6005_OK) { Error_Handler(); } } while (0)
/* Para los tests de error: la llamada debe devolver exactamente el estado esperado */
#define CME_EXPECT(x, st)  do { if ((x) != (st)) { Error_Handler(); } } while (0)
/* PON es salida push-pull: leer IDR devuelve el nivel que escribió la librería */
#define CME_PON(nivel)  do { if (HAL_GPIO_ReadPin(CME_PON_GPIO_Port, CME_PON_Pin) != (nivel)) { Error_Handler(); } } while (0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* Diagnóstico de la recepción real: los escribe HAL_GPIO_EXTI_Callback */
static volatile uint32_t cme_inicio_pulso = 0;
static volatile uint32_t cme_ultimo_pulso = 0;   /**< Duración del último pulso de NTCO [ms] */
static volatile uint32_t cme_pulsos = 0;         /**< Pulsos completos vistos */

/* Tramas simuladas: valores elegidos para que casi todos los bits de datos cambien entre sí.
 * C es A un minuto después y con UT1 negativa: prueba que la sincronía sigue tras una trama
 * descartada y los dos signos de UT1 */
static const CME6005_Tiempo_t CME_SIM_A = { .minutos = 57, .horas = 23, .dia_del_anio = 366,
	.anio = 28, .dst = 2, .anio_bisiesto = 1, .segundo_intercalar = 1, .correccion_ut1 = 7 };
static const CME6005_Tiempo_t CME_SIM_C = { .minutos = 58, .horas = 23, .dia_del_anio = 366,
	.anio = 28, .dst = 2, .anio_bisiesto = 1, .segundo_intercalar = 1, .correccion_ut1 = -3 };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void CME_PonerBits(uint8_t* b, uint8_t pos, uint8_t valor, uint8_t n);
static void CME_Codificar(const CME6005_Tiempo_t* t, uint8_t* b);
static void CME_Pulso(uint32_t ms);
static void CME_Enviar(const uint8_t* b, uint8_t desde, uint8_t hasta);
static void CME_EnviarTrama(const uint8_t* b);
static void CME_CheckIgual(const CME6005_Tiempo_t* a, const CME6005_Tiempo_t* b);
static void CME_CheckSinTrama(void);
static void CME_CheckRangos(const CME6005_Tiempo_t* t);
static int32_t CME_MinutoDelAnio(const CME6005_Tiempo_t* t);
static char CME_Simbolo(uint32_t ms);
static uint32_t CME_EsperarTrama(CME6005_Tiempo_t* t);
static void CME_Print(const CME6005_Tiempo_t* t);
static void CME6005_TestSuite(void);
static void CME6005_TestPreInit(void);
static void CME6005_TestEncendido(void);
static void CME6005_TestErrores(void);
static void CME6005_TestDecodificacion(void);
static void CME6005_TestResync(void);
static void CME6005_TestApagado(void);
static void CME6005_TestRecepcion(void);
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "CME6005 (WWVB) TEST" COLOR_RESET "\r\n");

  /* Los flancos reales de NTCO no llegan a la librería hasta la prueba de recepción:
   * las pruebas simuladas llaman a los callbacks directamente */
  HAL_NVIC_DisableIRQ(CME_NTC_EXTI_IRQn);
  CME6005_TestPreInit();

  if (CME6005_Init(CME_PON_GPIO_Port, CME_PON_Pin) != CME6005_OK)
  {
	  Error_Handler();
  }
  else
  {
	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  }
  CME_PON(GPIO_PIN_SET);      /* Init deja el módulo apagado */

  /* La suite corre una sola vez: la parte simulada tarda ~4 min y la real depende de la señal */
  CME6005_TestSuite();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
#if CME_PRUEBA_SENAL
	  /* -- Reloj: imprime cada trama válida que llega (una por minuto con buena señal) -- */
	  CME6005_Tiempo_t t;
	  CME_EsperarTrama(&t);
	  CME_CheckRangos(&t);
	  CME_Print(&t);
#endif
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
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CME_PON_GPIO_Port, CME_PON_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : CME_PON_Pin */
  GPIO_InitStruct.Pin = CME_PON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CME_PON_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CME_NTC_Pin */
  GPIO_InitStruct.Pin = CME_NTC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(CME_NTC_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* printf por USART1 (PA9): syscalls.c redirige _write a esta función débil */
int __io_putchar(int ch)
{
	uint8_t c = (uint8_t)ch;
	HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
	return ch;
}

/* NTCO genera interrupción en ambos flancos: el nivel actual dice cuál fue.
 * Además de alimentar a la librería mide el pulso para el diagnóstico en terminal */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin != CME_NTC_Pin)
	{
		return;
	}

	if (HAL_GPIO_ReadPin(CME_NTC_GPIO_Port, CME_NTC_Pin) == GPIO_PIN_SET)
	{
		CME6005_NTCO_RisingEdgeCallback();
		cme_inicio_pulso = HAL_GetTick();
	}
	else
	{
		CME6005_NTCO_FallingEdgeCallback();
		cme_ultimo_pulso = HAL_GetTick() - cme_inicio_pulso;
		cme_pulsos++;
	}
}

/* Escribe 'valor' en n bits a partir de 'pos', el más significativo primero (como WWVB) */
static void CME_PonerBits(uint8_t* b, uint8_t pos, uint8_t valor, uint8_t n)
{
	for (uint8_t i = 0; i < n; i++)
	{
		b[pos + i] = (valor >> (n - 1U - i)) & 1U;
	}
}

/* Codificador WWVB independiente de la librería (formato NIST): genera la trama que el
 * receptor entregaría para el tiempo 't' */
static void CME_Codificar(const CME6005_Tiempo_t* t, uint8_t* b)
{
	static const uint8_t marcas[] = {0, 9, 19, 29, 39, 49, 59};
	const uint8_t ut1 = (uint8_t)((t->correccion_ut1 < 0) ? -t->correccion_ut1 : t->correccion_ut1);

	memset(b, 0, CME6005_FRAME_BITS);
	for (uint8_t i = 0; i < sizeof(marcas); i++)
	{
		b[marcas[i]] = CME_MARCA;
	}
	CME_PonerBits(b,  1, t->minutos / 10U, 3);
	CME_PonerBits(b,  5, t->minutos % 10U, 4);
	CME_PonerBits(b, 12, t->horas / 10U, 2);
	CME_PonerBits(b, 15, t->horas % 10U, 4);
	CME_PonerBits(b, 22, (uint8_t)(t->dia_del_anio / 100U), 2);
	CME_PonerBits(b, 25, (uint8_t)((t->dia_del_anio / 10U) % 10U), 4);
	CME_PonerBits(b, 30, (uint8_t)(t->dia_del_anio % 10U), 4);
	CME_PonerBits(b, 36, (t->correccion_ut1 >= 0) ? 0x5U : 0x2U, 3);   /* Signo: +,-,+ */
	CME_PonerBits(b, 40, ut1, 4);
	CME_PonerBits(b, 45, t->anio / 10U, 4);
	CME_PonerBits(b, 50, t->anio % 10U, 4);
	b[55] = t->anio_bisiesto;
	b[56] = t->segundo_intercalar;
	CME_PonerBits(b, 57, t->dst, 2);
}

/* Un pulso de NTCO simulado: subida, 'ms' de portadora caída, bajada */
static void CME_Pulso(uint32_t ms)
{
	CME6005_NTCO_RisingEdgeCallback();
	HAL_Delay(ms);
	CME6005_NTCO_FallingEdgeCallback();
}

/* Envía los bits [desde, hasta) de la trama simulada */
static void CME_Enviar(const uint8_t* b, uint8_t desde, uint8_t hasta)
{
	static const uint32_t duracion[] = {CME_SIM_CERO_MS, CME_SIM_UNO_MS, CME_SIM_MARCA_MS};

	for (uint8_t i = desde; i < hasta; i++)
	{
		CME_Pulso(duracion[b[i]]);
	}
}

/* Trama completa precedida del marcador del segundo 59 anterior: con el P0 de la trama forman
 * los dos marcadores seguidos que la librería necesita para sincronizar */
static void CME_EnviarTrama(const uint8_t* b)
{
	printf("Enviando trama simulada (~25 s)...\r\n");
	CME_Pulso(CME_SIM_MARCA_MS);
	CME_Enviar(b, 0, CME6005_FRAME_BITS);
}

/* Campo a campo: memcmp compararía también el relleno de la estructura */
static void CME_CheckIgual(const CME6005_Tiempo_t* a, const CME6005_Tiempo_t* b)
{
	if (a->minutos != b->minutos || a->horas != b->horas || a->dia_del_anio != b->dia_del_anio ||
		a->anio != b->anio || a->dst != b->dst || a->anio_bisiesto != b->anio_bisiesto ||
		a->segundo_intercalar != b->segundo_intercalar || a->correccion_ut1 != b->correccion_ut1)
	{
		Error_Handler();
	}
}

/* No debe haber trama: ni lista ni descartada */
static void CME_CheckSinTrama(void)
{
	CME6005_Tiempo_t t;

	if (CME6005_IsFrameReady() != 0U)
	{
		Error_Handler();
	}
	CME_EXPECT(CME6005_GetTime(&t), CME6005_NOT_READY);
}

/* Rangos de una trama real (2000-2099: bisiesto si el año es múltiplo de 4) */
static void CME_CheckRangos(const CME6005_Tiempo_t* t)
{
	if (t->minutos > 59U || t->horas > 23U || t->dia_del_anio < 1U || t->dia_del_anio > 366U ||
		t->anio > 99U || t->dst > 3U || t->correccion_ut1 < -9 || t->correccion_ut1 > 9 ||
		t->segundo_intercalar > 1U || t->anio_bisiesto != ((t->anio % 4U) == 0U) ||
		(t->dia_del_anio == 366U && !t->anio_bisiesto))
	{
		Error_Handler();
	}
}

static int32_t CME_MinutoDelAnio(const CME6005_Tiempo_t* t)
{
	return ((int32_t)t->dia_del_anio - 1) * 1440 + (int32_t)t->horas * 60 + t->minutos;
}

/* Misma clasificación que la librería, con sus umbrales calibrables del .h */
static char CME_Simbolo(uint32_t ms)
{
	if (ms < CME6005_PULSE_MIN_MS || ms > CME6005_PULSE_MAX_MS)
	{
		return '?';
	}
	if (ms < CME6005_BIT0_THRESHOLD_MS)
	{
		return '0';
	}
	return (ms < CME6005_BIT1_THRESHOLD_MS) ? '1' : 'M';
}

/* Espera una trama real imprimiendo cada pulso (0, 1, M, ? = ruido); dos M seguidas abren línea
 * nueva, así cada línea es un minuto. Devuelve el tick en que llegó; timeout = prueba fallida */
static uint32_t CME_EsperarTrama(CME6005_Tiempo_t* t)
{
	const uint32_t t0 = HAL_GetTick();
	uint32_t vistos = cme_pulsos;
	uint32_t ultimo = t0;
	char previo = 0;

	for (;;)
	{
		const CME6005_Status_t st = CME6005_GetTime(t);
		if (st == CME6005_OK)
		{
			printf("\r\n");
			return HAL_GetTick();
		}
		if (st == CME6005_FRAME_ERROR)
		{
			printf(COLOR_RED " [trama descartada]" COLOR_RESET "\r\n");
		}
		else if (st != CME6005_NOT_READY)
		{
			Error_Handler();
		}

		if (cme_pulsos != vistos)
		{
			const char c = CME_Simbolo(cme_ultimo_pulso);
			vistos = cme_pulsos;
			ultimo = HAL_GetTick();
			if (c == 'M' && previo == 'M')
			{
				printf("\r\n");
			}
			putchar(c);
			fflush(stdout);
			previo = c;
		}
		else if (HAL_GetTick() - ultimo > CME_PUNTO_MS)
		{
			ultimo = HAL_GetTick();
			putchar('.');
			fflush(stdout);
		}

		if (HAL_GetTick() - t0 > CME_TIMEOUT_MS)
		{
			printf("\r\nSin trama en %lu min: revisar antena/orientacion\r\n", CME_TIMEOUT_MS / 60000UL);
			Error_Handler();
		}
		HAL_Delay(10);
	}
}

static void CME_Print(const CME6005_Tiempo_t* t)
{
	const int8_t u = t->correccion_ut1;

	printf("20%02u  dia %03u  %02u:%02u UTC  UT1 %c0.%u s  bisiesto=%u  LSW=%u  DST=%u%u\r\n",
		   t->anio, t->dia_del_anio, t->horas, t->minutos, (u < 0) ? '-' : '+',
		   (unsigned)((u < 0) ? -u : u), t->anio_bisiesto, t->segundo_intercalar,
		   (t->dst >> 1) & 1U, t->dst & 1U);
}

static void CME6005_TestSuite(void)
{
	CME6005_TestEncendido();
	HAL_Delay(2000);

	CME6005_TestErrores();
	HAL_Delay(2000);

	CME6005_TestDecodificacion();
	HAL_Delay(2000);

	CME6005_TestResync();
	HAL_Delay(2000);

	CME6005_TestApagado();
	HAL_Delay(2000);

#if CME_PRUEBA_SENAL
	CME6005_TestRecepcion();
#endif
}

static void CME6005_TestPreInit(void)
{
	CME6005_Tiempo_t t;

	/* -- Antes de Init todo devuelve NOT_INITIALIZED sin tocar PON (CubeMX lo deja en HIGH: apagado)
	 *    y los callbacks se ignoran -- */
	CME_EXPECT(CME6005_DeInit(), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_PowerOn(), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_PowerDown(), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_Reset(), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_GetTime(&t), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_GetTime(NULL), CME6005_INVALID_PARAM);   /* Parámetros antes que Init */
	CME_Pulso(CME_SIM_MARCA_MS);
	if (CME6005_IsFrameReady() != 0U)
	{
		Error_Handler();
	}
	CME_PON(GPIO_PIN_SET);
}

static void CME6005_TestEncendido(void)
{
	/* -- PowerOn: PON a LOW y espera el arranque del CME6005 antes de volver -- */
	printf(COLOR_YELLOW "[Encendido]" COLOR_RESET "\r\n");
	uint32_t t0 = HAL_GetTick();
	CME_CHECK(CME6005_PowerOn());
	if (HAL_GetTick() - t0 < CME6005_POWER_ON_DELAY_MS)
	{
		Error_Handler();
	}
	CME_PON(GPIO_PIN_RESET);
	CME_CheckSinTrama();

	/* -- PowerDown: PON a HIGH. Encender de nuevo vuelve a funcionar -- */
	CME_CHECK(CME6005_PowerDown());
	CME_PON(GPIO_PIN_SET);
	CME_CHECK(CME6005_PowerOn());
	CME_PON(GPIO_PIN_RESET);
	printf(COLOR_GREEN "Encendido OK" COLOR_RESET "\r\n");
}

static void CME6005_TestErrores(void)
{
	/* -- Init con puerto NULL: INVALID_PARAM sin tocar la configuración ni PON (el módulo sigue
	 *    encendido: no se llega al re-Init) -- */
	printf(COLOR_YELLOW "[Errores]" COLOR_RESET "\r\n");
	CME_EXPECT(CME6005_Init(NULL, CME_PON_Pin), CME6005_INVALID_PARAM);
	CME_PON(GPIO_PIN_RESET);

	/* -- GetTime(NULL) ya inicializado: INVALID_PARAM -- */
	CME_EXPECT(CME6005_GetTime(NULL), CME6005_INVALID_PARAM);

	/* El driver conserva los pines anteriores */
	CME_CHECK(CME6005_PowerDown());
	CME_PON(GPIO_PIN_SET);
	CME_CHECK(CME6005_PowerOn());
	CME_PON(GPIO_PIN_RESET);
	printf(COLOR_GREEN "Errores OK" COLOR_RESET "\r\n");
}

static void CME6005_TestDecodificacion(void)
{
	uint8_t b[CME6005_FRAME_BITS];
	CME6005_Tiempo_t t;

	/* -- Trama A: sincroniza con 59+P0, queda lista al bit 59 y se decodifica igual a lo enviado.
	 *    GetTime la consume: la segunda llamada ya no tiene trama -- */
	printf(COLOR_YELLOW "[Decodificacion]" COLOR_RESET "\r\n");
	CME_CHECK(CME6005_Reset());
	CME_Codificar(&CME_SIM_A, b);
	CME_EnviarTrama(b);
	if (CME6005_IsFrameReady() != 1U)
	{
		Error_Handler();
	}
	CME_CHECK(CME6005_GetTime(&t));
	CME_CheckIgual(&t, &CME_SIM_A);
	CME_Print(&t);
	CME_CheckSinTrama();

	/* -- Trama B: marcadores bien pero unidades de minuto = 15 (BCD inválido).
	 *    Se descarta: FRAME_ERROR una sola vez y después NOT_READY. Sin re-sincronizar: el
	 *    siguiente pulso es ya el P0 de la trama siguiente -- */
	CME_Codificar(&CME_SIM_A, b);
	CME_PonerBits(b, 5, 0xFU, 4);
	printf("Enviando trama simulada (~25 s)...\r\n");
	CME_Enviar(b, 0, CME6005_FRAME_BITS);
	if (CME6005_IsFrameReady() != 0U)
	{
		Error_Handler();
	}
	CME_EXPECT(CME6005_GetTime(&t), CME6005_FRAME_ERROR);
	CME_CheckSinTrama();

	/* -- Trama C (A + 1 min, UT1 negativa): la sincronía sobrevive a la trama descartada -- */
	CME_Codificar(&CME_SIM_C, b);
	printf("Enviando trama simulada (~25 s)...\r\n");
	CME_Enviar(b, 0, CME6005_FRAME_BITS);
	CME_CHECK(CME6005_GetTime(&t));
	CME_CheckIgual(&t, &CME_SIM_C);
	CME_Print(&t);
	printf(COLOR_GREEN "Decodificacion OK" COLOR_RESET "\r\n");
}

static void CME6005_TestResync(void)
{
	uint8_t b[CME6005_FRAME_BITS];

	/* -- Cada perturbación a mitad de trama debe tirarla: aunque luego llegue el resto de la
	 *    trama, no se entrega nada (los marcadores sueltos no bastan para re-sincronizar) -- */
	printf(COLOR_YELLOW "[Resync]" COLOR_RESET "\r\n");

	/* Pulso de ruido (< CME6005_PULSE_MIN_MS) */
	printf("Ruido...\r\n");
	CME_CHECK(CME6005_Reset());
	CME_Codificar(&CME_SIM_A, b);
	CME_Pulso(CME_SIM_MARCA_MS);
	CME_Enviar(b, 0, 20);
	CME_Pulso(CME_SIM_RUIDO_MS);
	CME_Enviar(b, 20, CME6005_FRAME_BITS);
	CME_CheckSinTrama();

	/* Marcador en posición de datos */
	printf("Marcador fuera de lugar...\r\n");
	CME_CHECK(CME6005_Reset());
	b[5] = CME_MARCA;
	CME_EnviarTrama(b);
	CME_CheckSinTrama();

	/* Dato en posición de marcador (P2) */
	printf("Marcador ausente...\r\n");
	CME_CHECK(CME6005_Reset());
	CME_Codificar(&CME_SIM_A, b);
	b[19] = 0U;
	CME_EnviarTrama(b);
	CME_CheckSinTrama();

	/* Reset explícito a mitad de trama */
	printf("Reset...\r\n");
	CME_CHECK(CME6005_Reset());
	CME_Codificar(&CME_SIM_A, b);
	CME_Pulso(CME_SIM_MARCA_MS);
	CME_Enviar(b, 0, 30);
	CME_CHECK(CME6005_Reset());
	CME_Enviar(b, 30, CME6005_FRAME_BITS);
	CME_CheckSinTrama();
	printf(COLOR_GREEN "Resync OK" COLOR_RESET "\r\n");
}

static void CME6005_TestApagado(void)
{
	uint8_t b[CME6005_FRAME_BITS];

	/* -- Apagado, la librería ignora los flancos: una trama completa no produce nada -- */
	printf(COLOR_YELLOW "[Apagado]" COLOR_RESET "\r\n");
	CME_CHECK(CME6005_PowerDown());
	CME_PON(GPIO_PIN_SET);
	CME_Codificar(&CME_SIM_A, b);
	CME_EnviarTrama(b);
	CME_CheckSinTrama();

	/* -- Re-Init: desinicializa primero, deja el módulo apagado y se puede encender -- */
	CME_CHECK(CME6005_PowerOn());
	CME_CHECK(CME6005_Init(CME_PON_GPIO_Port, CME_PON_Pin));
	CME_PON(GPIO_PIN_SET);
	CME_CHECK(CME6005_PowerOn());
	CME_PON(GPIO_PIN_RESET);

	/* -- DeInit: apaga el módulo, ignora los flancos y todo vuelve a NOT_INITIALIZED.
	 *    Un segundo DeInit también. Init lo deja funcionando de nuevo -- */
	CME_CHECK(CME6005_DeInit());
	CME_PON(GPIO_PIN_SET);
	CME_EnviarTrama(b);
	if (CME6005_IsFrameReady() != 0U)
	{
		Error_Handler();
	}
	CME_EXPECT(CME6005_PowerOn(), CME6005_NOT_INITIALIZED);
	CME_EXPECT(CME6005_DeInit(), CME6005_NOT_INITIALIZED);
	CME_CHECK(CME6005_Init(CME_PON_GPIO_Port, CME_PON_Pin));
	CME_CHECK(CME6005_PowerOn());
	CME_PON(GPIO_PIN_RESET);
	printf(COLOR_GREEN "Apagado OK" COLOR_RESET "\r\n");
}

static void CME6005_TestRecepcion(void)
{
	CME6005_Tiempo_t t1, t2;

	/* -- Señal real: dos tramas con valores en rango, y la diferencia entre ellas igual a los
	 *    minutos transcurridos en el MCU (se pueden perder minutos por ruido, no inventarlos) -- */
	printf(COLOR_YELLOW "[Recepcion]" COLOR_RESET "\r\n");
	printf("Esperando WWVB (max %lu min por trama). 0/1 = bit, M = marcador, ? = ruido, . = sin pulsos\r\n",
		   CME_TIMEOUT_MS / 60000UL);
	CME_CHECK(CME6005_Reset());
	__HAL_GPIO_EXTI_CLEAR_IT(CME_NTC_Pin);
	HAL_NVIC_ClearPendingIRQ(CME_NTC_EXTI_IRQn);
	HAL_NVIC_EnableIRQ(CME_NTC_EXTI_IRQn);

	const uint32_t tick1 = CME_EsperarTrama(&t1);
	CME_CheckRangos(&t1);
	CME_Print(&t1);

	const uint32_t tick2 = CME_EsperarTrama(&t2);
	CME_CheckRangos(&t2);
	CME_Print(&t2);

	int32_t dif = CME_MinutoDelAnio(&t2) - CME_MinutoDelAnio(&t1);
	if (dif < 0)
	{
		dif += (t1.anio_bisiesto ? 366 : 365) * 1440;   /* Cambio de año entre las dos */
	}
	if (dif != (int32_t)((tick2 - tick1 + 30000U) / 60000U))
	{
		Error_Handler();
	}
	printf(COLOR_GREEN "Recepcion OK" COLOR_RESET "\r\n");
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
  while (1)
  {
	  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
