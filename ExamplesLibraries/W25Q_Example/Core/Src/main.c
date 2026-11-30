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
#include "W25Q.h"
#include "ANSII_Codes.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* -- Parámetros de la batería de pruebas --
 * Las pruebas usan solo los sectores 0 y 1: su contenido se pierde */
#define W25Q_TEST_ADDR      (W25Q_SECTOR_SIZE - 8U)   /**< 8 bytes antes del fin del sector 0: la escritura cruza al sector 1 */
#define W25Q_MARCA_S0       0U                        /**< Marca en el sector 0 fuera del tramo de prueba */
#define W25Q_MARCA_S1       (W25Q_SECTOR_SIZE + 100U) /**< Marca en el sector 1 fuera del tramo de prueba */
#define W25Q_VERIF_MAX      64U                       /**< Bytes máximos que compara W25Q_Verificar */
#define W25Q_NOERASE_ADDR   (W25Q_SECTOR_SIZE + W25Q_PAGE_SIZE - 8U) /**< 8 bytes antes del fin de la página 0 del sector 1: WriteNoErase cruza de página */

/* Pin sin nada conectado para el Init fallido: GPIOB no tiene reloj, así que el
 * /CS real nunca baja y la memoria no contesta */
#define W25Q_CS_LIBRE_PORT  GPIOB
#define W25Q_CS_LIBRE_PIN   GPIO_PIN_0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define W25Q_CHECK(x)  do { if ((x) != W25Q_OK) { Error_Handler(); } } while (0)
/* Para los tests de error: la llamada debe devolver exactamente el estado esperado */
#define W25Q_EXPECT(x, st)  do { if ((x) != (st)) { Error_Handler(); } } while (0)

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
W25Q_Status_t status;
W25Q_Info_t   info;   /**< Chip detectado en el primer Init, referencia para los Re-Init */

static const uint8_t msgA[]   = "Hola W25Q! Cruzando sectores.";
static const uint8_t msgB[]   = "Adios W25Q! Reescribiendo RMW";
static const uint8_t marca0[] = "MARCA-S0";
static const uint8_t marca1[] = "MARCA-S1";

/* El test de WriteNoErase programa msgB sobre msgA byte a byte */
_Static_assert(sizeof(msgA) == sizeof(msgB), "msgA y msgB deben medir lo mismo");
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void W25Q_PrintJedecCrudo(void);
static void W25Q_Verificar(uint32_t addr, const uint8_t* esperado, uint32_t len);
static void W25Q_PrintInfo(const W25Q_Info_t* i);
static void W25Q_CheckMismoChip(void);
static void W25Q_TestSuite(void);
static void W25Q_TestPreInit(void);
static void W25Q_TestInfo(void);
static void W25Q_TestEscritura(void);
static void W25Q_TestBorrado(void);
static void W25Q_TestWriteNoErase(void);
static void W25Q_TestErrores(void);
static void W25Q_TestReInit(void);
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
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);   /* LED apagado hasta que Init vaya bien */
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "W25Q TEST" COLOR_RESET "\r\n");
  W25Q_TestPreInit();

  status = W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin);
  if(status != W25Q_OK)
  {
	  W25Q_PrintJedecCrudo();
	  Error_Handler();
  }
  else
  {
	  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  }

  /* -- La suite se ejecuta una sola vez: cada pasada borra los sectores 0 y 1 varias
   *    veces y en bucle gastaría sus ~100k ciclos de borrado en pocos días -- */
  W25Q_TestSuite();
  printf(COLOR_BOLD COLOR_GREEN "Todas las pruebas OK" COLOR_RESET "\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(W25_CS_GPIO_Port, W25_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : W25_CS_Pin */
  GPIO_InitStruct.Pin = W25_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(W25_CS_GPIO_Port, &GPIO_InitStruct);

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

/* Diagnóstico si Init falla: JEDEC ID (0x9F) en crudo. FF FF FF o 00 00 00 = MISO no
 * recibe nada (pin o cableado); otro valor = chip que responde pero no está soportado */
static void W25Q_PrintJedecCrudo(void)
{
	uint8_t cmd = 0x9FU, id[3] = {0};

	HAL_GPIO_WritePin(W25_CS_GPIO_Port, W25_CS_Pin, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi1, &cmd, 1U, W25Q_TIMEOUT_MS);
	HAL_SPI_Receive(&hspi1, id, 3U, W25Q_TIMEOUT_MS);
	HAL_GPIO_WritePin(W25_CS_GPIO_Port, W25_CS_Pin, GPIO_PIN_SET);
	printf("JEDEC crudo: %02X %02X %02X\r\n", id[0], id[1], id[2]);
}

/* Lee len bytes desde addr y los compara con esperado (NULL = todo 0xFF, borrado) */
static void W25Q_Verificar(uint32_t addr, const uint8_t* esperado, uint32_t len)
{
	uint8_t rx[W25Q_VERIF_MAX];

	if (len > sizeof(rx))
	{
		Error_Handler();
	}
	W25Q_CHECK(W25Q_Read(addr, rx, len));

	for (uint32_t i = 0; i < len; i++)
	{
		const uint8_t e = (esperado != NULL) ? esperado[i] : 0xFFU;
		if (rx[i] != e)
		{
			printf("0x%08lX: leido %02X, esperado %02X\r\n", (unsigned long)(addr + i), rx[i], e);
			Error_Handler();
		}
	}
}

static void W25Q_PrintInfo(const W25Q_Info_t* i)
{
	printf("JEDEC %02X %02X %02X | %lu KB | %lu sectores | %lu paginas | direccion %s\r\n",
		   i->manufacturer_id, i->memory_type, i->capacity_code,
		   (unsigned long)(i->capacity_bytes / 1024U),
		   (unsigned long)i->sector_count, (unsigned long)i->page_count,
		   (i->address_mode == W25Q_ADDRESS_MODE_4_BYTE) ? "4 bytes" : "3 bytes");
}

/* Tras un Re-Init se debe detectar exactamente el mismo chip que en el primer Init */
static void W25Q_CheckMismoChip(void)
{
	W25Q_Info_t i;

	W25Q_CHECK(W25Q_GetInfo(&i));
	if (i.type != info.type || i.manufacturer_id != info.manufacturer_id ||
		i.capacity_bytes != info.capacity_bytes || i.address_mode != info.address_mode)
	{
		W25Q_PrintInfo(&i);
		Error_Handler();
	}
}

static void W25Q_TestSuite(void)
{
	W25Q_TestInfo();
	HAL_Delay(2000);

	W25Q_TestEscritura();
	HAL_Delay(2000);

	W25Q_TestBorrado();
	HAL_Delay(2000);

	W25Q_TestWriteNoErase();
	HAL_Delay(2000);

	W25Q_TestErrores();
	HAL_Delay(2000);

	W25Q_TestReInit();
	HAL_Delay(2000);
}

static void W25Q_TestPreInit(void)
{
	W25Q_Info_t i;
	uint8_t rx[4] = {0xA5, 0xA5, 0xA5, 0xA5};

	/* -- Antes de Init: todo devuelve NOT_INITIALIZED sin tocar el bus ni el buffer.
	 *    El puntero NULL se comprueba antes que el estado: INVALID_PARAM -- */
	W25Q_EXPECT(W25Q_GetInfo(&i), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_GetInfo(NULL), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Read(0U, rx, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_Read(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Write(0U, msgA, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_Write(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_WriteNoErase(0U, msgA, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_WriteNoErase(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_EraseSector4K(0U), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_EraseChip(), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_DeInit(), W25Q_NOT_INITIALIZED);

	for (uint32_t k = 0; k < sizeof(rx); k++)
	{
		if (rx[k] != 0xA5U)
		{
			Error_Handler();
		}
	}
}

static void W25Q_TestInfo(void)
{
	/* -- Info: la geometría debe cuadrar con el código de capacidad del JEDEC ID
	 *    (capacidad = 2^código) y el modo de 4 bytes activarse solo por encima de 16 MB -- */
	printf(COLOR_YELLOW "[Info]" COLOR_RESET "\r\n");
	W25Q_CHECK(W25Q_GetInfo(&info));
	W25Q_PrintInfo(&info);

	if (info.capacity_code >= 32U || info.capacity_bytes != (1UL << info.capacity_code) ||
		info.sector_count * W25Q_SECTOR_SIZE != info.capacity_bytes ||
		info.page_count * W25Q_PAGE_SIZE != info.capacity_bytes ||
		(info.address_mode == W25Q_ADDRESS_MODE_4_BYTE) != (info.capacity_bytes > (16UL * 1024U * 1024U)))
	{
		Error_Handler();
	}
	printf(COLOR_GREEN "Info OK" COLOR_RESET "\r\n");
}

static void W25Q_TestEscritura(void)
{
	/* -- Partida conocida: sectores 0 y 1 borrados (todo 0xFF) -- */
	printf(COLOR_YELLOW "[Escritura]" COLOR_RESET "\r\n");
	W25Q_CHECK(W25Q_EraseSector4K(0U));
	W25Q_CHECK(W25Q_EraseSector4K(W25Q_SECTOR_SIZE));
	W25Q_Verificar(W25Q_MARCA_S0, NULL, W25Q_VERIF_MAX);
	W25Q_Verificar(W25Q_TEST_ADDR, NULL, sizeof(msgA));
	W25Q_Verificar(W25Q_MARCA_S1, NULL, W25Q_VERIF_MAX);

	/* -- Marcas fuera del tramo de prueba: Write debe conservarlas aunque borre el sector -- */
	W25Q_CHECK(W25Q_Write(W25Q_MARCA_S0, marca0, sizeof(marca0)));
	W25Q_CHECK(W25Q_Write(W25Q_MARCA_S1, marca1, sizeof(marca1)));

	/* -- Tramo destino borrado: se programa directamente, cruzando del sector 0 al 1 -- */
	W25Q_CHECK(W25Q_Write(W25Q_TEST_ADDR, msgA, sizeof(msgA)));
	W25Q_Verificar(W25Q_TEST_ADDR, msgA, sizeof(msgA));
	printf("Escrito: \"%s\"\r\n", (const char*)msgA);

	/* -- Tramo destino con datos: ciclo lectura-modificación-borrado en ambos sectores.
	 *    Las marcas deben sobrevivir al borrado de su sector -- */
	W25Q_CHECK(W25Q_Write(W25Q_TEST_ADDR, msgB, sizeof(msgB)));
	W25Q_Verificar(W25Q_TEST_ADDR, msgB, sizeof(msgB));
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));
	W25Q_Verificar(W25Q_MARCA_S1, marca1, sizeof(marca1));
	printf("Reescrito: \"%s\"\r\n", (const char*)msgB);
	printf(COLOR_GREEN "Escritura OK" COLOR_RESET "\r\n");
}

static void W25Q_TestBorrado(void)
{
	/* -- Borrado del sector 1 con una dirección interior: se borra el sector entero.
	 *    Los 8 primeros bytes del mensaje y la marca siguen en el sector 0 -- */
	printf(COLOR_YELLOW "[Borrado]" COLOR_RESET "\r\n");
	W25Q_CHECK(W25Q_EraseSector4K(W25Q_SECTOR_SIZE + 123U));
	W25Q_Verificar(W25Q_SECTOR_SIZE, NULL, sizeof(msgB) - 8U);
	W25Q_Verificar(W25Q_MARCA_S1, NULL, sizeof(marca1));
	W25Q_Verificar(W25Q_TEST_ADDR, msgB, 8U);
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));

	/* W25Q_EraseChip() no se prueba sobre un chip inicializado: tarda hasta minutos */
	printf(COLOR_GREEN "Borrado OK" COLOR_RESET "\r\n");
}

static void W25Q_TestWriteNoErase(void)
{
	uint8_t and_ab[sizeof(msgA)];

	/* -- El sector 1 quedó borrado en [Borrado]: se programa directamente cruzando
	 *    de la página 0 a la 1, sin tocar los bytes vecinos. No gasta ciclos de borrado -- */
	printf(COLOR_YELLOW "[WriteNoErase]" COLOR_RESET "\r\n");
	W25Q_Verificar(W25Q_NOERASE_ADDR - 1U, NULL, sizeof(msgA) + 2U);
	W25Q_CHECK(W25Q_WriteNoErase(W25Q_NOERASE_ADDR, msgA, sizeof(msgA)));
	W25Q_Verificar(W25Q_NOERASE_ADDR, msgA, sizeof(msgA));
	W25Q_Verificar(W25Q_NOERASE_ADDR - 1U, NULL, 1U);
	W25Q_Verificar(W25Q_NOERASE_ADDR + sizeof(msgA), NULL, 1U);

	/* -- Sobre datos previos sin borrar: solo bajan bits, queda msgA AND msgB y
	 *    aun así devuelve OK (comportamiento documentado) -- */
	for (uint32_t k = 0; k < sizeof(and_ab); k++)
	{
		and_ab[k] = msgA[k] & msgB[k];
	}
	W25Q_CHECK(W25Q_WriteNoErase(W25Q_NOERASE_ADDR, msgB, sizeof(msgB)));
	W25Q_Verificar(W25Q_NOERASE_ADDR, and_ab, sizeof(and_ab));

	/* El sector 0 no se ha tocado */
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));
	printf(COLOR_GREEN "WriteNoErase OK" COLOR_RESET "\r\n");
}

static void W25Q_TestErrores(void)
{
	const uint32_t cap = info.capacity_bytes;
	uint8_t rx[8] = {0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5, 0xA5};

	/* -- Punteros NULL -- */
	printf(COLOR_YELLOW "[Errores]" COLOR_RESET "\r\n");
	W25Q_EXPECT(W25Q_GetInfo(NULL), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Read(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Write(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);

	/* -- Rangos fuera de la capacidad: empezando en el final, cruzándolo y con
	 *    una dirección que desbordaría addr + len. No se lee ni escribe nada -- */
	W25Q_EXPECT(W25Q_Read(cap, rx, 1U), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Read(cap - 4U, rx, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Read(0xFFFFFFFFUL, rx, 2U), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Write(cap, msgA, 1U), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Write(cap - 4U, msgA, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_WriteNoErase(0U, NULL, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_WriteNoErase(cap, msgA, 1U), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_WriteNoErase(cap - 4U, msgA, sizeof(rx)), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_EraseSector4K(cap), W25Q_INVALID_PARAM);
	for (uint32_t k = 0; k < sizeof(rx); k++)
	{
		if (rx[k] != 0xA5U)
		{
			Error_Handler();
		}
	}

	/* -- Longitud 0: no hace nada y devuelve OK. Los últimos bytes sí son legibles -- */
	W25Q_CHECK(W25Q_Read(cap, rx, 0U));
	W25Q_CHECK(W25Q_Write(0U, msgA, 0U));
	W25Q_CHECK(W25Q_WriteNoErase(0U, msgA, 0U));
	W25Q_CHECK(W25Q_Read(cap - 4U, rx, 4U));

	/* -- Init con handle o puerto NULL: se rechaza antes de tocar el estado, el driver
	 *    sigue funcionando -- */
	W25Q_EXPECT(W25Q_Init(NULL, W25_CS_GPIO_Port, W25_CS_Pin), W25Q_INVALID_PARAM);
	W25Q_EXPECT(W25Q_Init(&hspi1, NULL, W25_CS_Pin), W25Q_INVALID_PARAM);
	W25Q_CheckMismoChip();
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));
	printf(COLOR_GREEN "Errores OK" COLOR_RESET "\r\n");
}

static void W25Q_TestReInit(void)
{
	W25Q_Info_t i;
	uint8_t rx[4];

	/* -- Init sobre un driver ya inicializado: DeInit interno (Deep Power-Down), 0xAB lo
	 *    despierta, reset y detección de nuevo. Mismo chip y los datos no se pierden -- */
	printf(COLOR_YELLOW "[ReInit]" COLOR_RESET "\r\n");
	W25Q_CHECK(W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin));
	W25Q_CheckMismoChip();
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));

	/* -- DeInit explícito: todo devuelve NOT_INITIALIZED, un segundo DeInit también.
	 *    Init saca a la memoria del Deep Power-Down y los datos siguen ahí -- */
	W25Q_CHECK(W25Q_DeInit());
	W25Q_EXPECT(W25Q_DeInit(), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_GetInfo(&i), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_Read(0U, rx, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_WriteNoErase(0U, msgA, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_CHECK(W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin));
	W25Q_CheckMismoChip();
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));

	/* -- Init en un /CS sin memoria: el chip no contesta y debe fallar. El driver queda
	 *    sin inicializar, así que todo devuelve NOT_INITIALIZED -- */
	if (W25Q_Init(&hspi1, W25Q_CS_LIBRE_PORT, W25Q_CS_LIBRE_PIN) == W25Q_OK)
	{
		Error_Handler();
	}
	W25Q_EXPECT(W25Q_GetInfo(&i), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_Read(0U, rx, sizeof(rx)), W25Q_NOT_INITIALIZED);
	W25Q_EXPECT(W25Q_EraseChip(), W25Q_NOT_INITIALIZED);

	/* -- Vuelta al /CS real: el driver arranca de nuevo -- */
	W25Q_CHECK(W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin));
	W25Q_CheckMismoChip();
	W25Q_Verificar(W25Q_MARCA_S0, marca0, sizeof(marca0));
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
  while (1)
  {
	  HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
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
