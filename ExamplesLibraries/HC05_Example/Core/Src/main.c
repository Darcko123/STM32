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
#include "HC05.h"
#include "ANSII_Codes.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* -- Parámetros de la batería de pruebas (se graban en la flash del módulo) -- */
#define HC05_TEST_NAME      "HC05_Darcko"     /**< Nombre visible al buscar dispositivos */
#define HC05_TEST_PIN       "3190"          /**< PIN para emparejar desde el teléfono */
#define HC05_TEST_BAUD      38400U          /**< Este clon reporta 38400 aunque acepte AT+UART=115200 */
/* ponytail: este clon ignora AT+UART en modo datos (AT+UART? dice 38400 y transmite a 115200).
 * Si el eco vuelve a salir corrupto, ajustar a mano a 38400/115200 */
#define HC05_DATA_BAUD      115200U         /**< Baudrate real del modo datos, medido */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* La llamada debe devolver exactamente el estado esperado; si no, informa y se detiene */
#define HC05_EXPECT(x, st)  do { HC05_Status_t s_ = (x); if (s_ != (st)) { \
        printf(COLOR_RED "FALLO linea %d: %s -> %d (esperado %d)" COLOR_RESET "\r\n", \
               __LINE__, #x, (int)s_, (int)(st)); Error_Handler(); } } while (0)
#define HC05_CHECK(x)       HC05_EXPECT(x, HC05_OK)
/* Condición que debe cumplirse; si no, informa y se detiene */
#define HC05_ASSERT(c)      do { if (!(c)) { \
        printf(COLOR_RED "FALLO linea %d: %s" COLOR_RESET "\r\n", __LINE__, #c); \
        Error_Handler(); } } while (0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static const char* CausaReset(void);
static void HC05_TestPreInit(void);
static uint8_t HC05_TestConfig(void);
static void HC05_TestErrores(void);
static void HC05_TestModoDatos(void);
static void HC05_Eco(void);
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
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "HC-05 TEST" COLOR_RESET "\r\n");
  printf("Reset por: %s\r\n", CausaReset());
  HC05_TestPreInit();

  /* EN = PB10, alimentación por Q1/Q2 = PB13: Init corta VCC y arranca en modo AT */
  printf(COLOR_YELLOW "[Init]" COLOR_RESET "\r\n");
  HC05_CHECK(HC05_Init(&huart2, HC_EN_GPIO_Port, HC_EN_Pin, HC_Power_GPIO_Port, HC_Power_Pin));
  HC05_CHECK(HC05_Test());
  printf(COLOR_GREEN "Modo AT OK" COLOR_RESET "\r\n");

  uint8_t pin_ok = HC05_TestConfig();
  HC05_TestErrores();
  HC05_TestModoDatos();

  printf(COLOR_BOLD COLOR_GREEN "Todo OK. Empareja '" HC05_TEST_NAME "' (PIN %s) y envía texto: se devuelve como eco"
         COLOR_RESET "\r\n", pin_ok ? HC05_TEST_PIN : "de fábrica, normalmente 1234 o 0000");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  HC05_Eco();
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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, HC_EN_Pin|HC_Power_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : HC_EN_Pin HC_Power_Pin */
  GPIO_InitStruct.Pin = HC_EN_Pin|HC_Power_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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

/* En modo datos la librería recibe por IT (USART2 global interrupt en el .ioc) */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	HC05_UART_RxCpltCallback(huart);
}

/* Un overrun (ORE) aborta la recepción por IT: la librería la rearma */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	HC05_UART_ErrorCallback(huart);
}

/* Por qué arrancó el MCU (RCC->CSR). Un POR acompaña siempre a BOR y PIN: se revisa antes */
static const char* CausaReset(void)
{
	const char* causa = "desconocida";

	if      (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) { causa = "watchdog IWDG"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) { causa = "watchdog WWDG"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) { causa = "bajo consumo"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  { causa = "software (o el depurador)"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  { causa = "encendido / caída total de VDD (POR/PDR)"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST))  { causa = "caída de tensión (BOR)"; }
	else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  { causa = "pin NRST (botón o ruido)"; }

	__HAL_RCC_CLEAR_RESET_FLAGS();
	return causa;
}

static void HC05_TestPreInit(void)
{
	char buf[HC05_NAME_SIZE];

	/* -- Antes de Init: todo devuelve NOT_INITIALIZED; NULL se comprueba antes que el estado -- */
	printf(COLOR_YELLOW "[Pre-Init]" COLOR_RESET "\r\n");
	HC05_EXPECT(HC05_Test(), HC05_NOT_INITIALIZED);
	HC05_EXPECT(HC05_DeInit(), HC05_NOT_INITIALIZED);
	HC05_EXPECT(HC05_GetName(buf), HC05_NOT_INITIALIZED);
	HC05_EXPECT(HC05_GetName(NULL), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_Init(NULL, HC_EN_GPIO_Port, HC_EN_Pin, HC_Power_GPIO_Port, HC_Power_Pin),
	            HC05_INVALID_PARAM);
	printf(COLOR_GREEN "Pre-Init OK" COLOR_RESET "\r\n");
}

/* Algunos clones rechazan ciertos comandos con FAIL (HC05_ERROR): se avisa y se sigue.
 * Cualquier otro error (TIMEOUT, etc.) sí detiene el test */
static uint8_t HC05_Soportado(HC05_Status_t st, const char* cmd)
{
	if (st == HC05_OK) { return 1U; }
	if (st != HC05_ERROR)
	{
		printf(COLOR_RED "FALLO %s -> %d" COLOR_RESET "\r\n", cmd, (int)st);
		Error_Handler();
	}
	printf(COLOR_YELLOW "%s no soportado por este modulo" COLOR_RESET "\r\n", cmd);
	return 0U;
}

/* Devuelve 1 si el módulo aceptó HC05_TEST_PIN */
static uint8_t HC05_TestConfig(void)
{
	char addr[HC05_ADDR_SIZE];
	char name[HC05_NAME_SIZE];
	char pin[HC05_PIN_SIZE];
	HC05_Role_t role;
	HC05_ConnectMode_t mode;
	uint32_t baud;

	/* -- Cada Set se comprueba leyendo el valor de vuelta con su Get -- */
	printf(COLOR_YELLOW "[Config]" COLOR_RESET "\r\n");


	HC05_CHECK(HC05_GetAddress(addr));
	printf("ADDR=%s\r\n", addr);

	HC05_CHECK(HC05_SetName(HC05_TEST_NAME));
	HC05_CHECK(HC05_GetName(name));
	printf("NAME=%s\r\n", name);
	HC05_ASSERT(strcasecmp(name, HC05_TEST_NAME) == 0);  /* este clon guarda el nombre en mayúsculas */

	uint8_t pin_ok = HC05_Soportado(HC05_SetPin(HC05_TEST_PIN), "AT+PSWD=");
	if (pin_ok)
	{
		HC05_CHECK(HC05_GetPin(pin));
		printf("PIN=%s\r\n", pin);
		HC05_ASSERT(strcmp(pin, HC05_TEST_PIN) == 0);
	}

	HC05_CHECK(HC05_SetRole(HC05_ROLE_SLAVE));
	HC05_CHECK(HC05_GetRole(&role));
	printf("ROLE=%d\r\n", (int)role);
	HC05_ASSERT(role == HC05_ROLE_SLAVE);

	if (HC05_Soportado(HC05_SetConnectMode(HC05_CONNECT_MODE_ANY), "AT+CMODE="))
	{
		HC05_CHECK(HC05_GetConnectMode(&mode));
		printf("CMODE=%d\r\n", (int)mode);
		HC05_ASSERT(mode == HC05_CONNECT_MODE_ANY);
	}

	/* -- Baudrate de datos: se lee al arrancar (lo que quedó guardado), tras el Set y
	 *    tras un reinicio en frío (Init corta VCC): solo el último prueba que se guardó -- */
	uint8_t uart_ok = HC05_Soportado(HC05_GetDataBaudrate(&baud), "AT+UART?");
	if (uart_ok) { printf("Baud guardado al arrancar (AT+UART?)=%lu\r\n", (unsigned long)baud); }
	HC05_CHECK(HC05_SetDataBaudrate(HC05_TEST_BAUD));
	if (uart_ok)
	{
		HC05_CHECK(HC05_GetDataBaudrate(&baud));
		printf("Baud guardado tras AT+UART= (AT+UART?)=%lu\r\n", (unsigned long)baud);
		HC05_ASSERT(baud == HC05_TEST_BAUD);

		HC05_CHECK(HC05_Init(&huart2, HC_EN_GPIO_Port, HC_EN_Pin, HC_Power_GPIO_Port, HC_Power_Pin));
		HC05_CHECK(HC05_GetDataBaudrate(&baud));
		printf("Baud guardado tras reiniciar (AT+UART?)=%lu\r\n", (unsigned long)baud);
		HC05_ASSERT(baud == HC05_TEST_BAUD);
	}
	printf(COLOR_GREEN "Config OK" COLOR_RESET "\r\n");
	return pin_ok;
}

static void HC05_TestErrores(void)
{
	uint8_t b = 0;

	/* -- Parámetros inválidos: se rechazan sin enviar nada y el módulo sigue respondiendo -- */
	printf(COLOR_YELLOW "[Errores]" COLOR_RESET "\r\n");
	HC05_EXPECT(HC05_SetName(""), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetName("NombreDemasiadoLargo_21"), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetPin("12a4"), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetPin("12345"), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetRole((HC05_Role_t)3), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetConnectMode((HC05_ConnectMode_t)3), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetFixedAddressToConnect("zz:1:2"), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_SetDataBaudrate(1000U), HC05_INVALID_PARAM);
	HC05_EXPECT(HC05_EnterDataMode(1000U), HC05_INVALID_PARAM);

	/* -- Funciones de modo datos en modo AT -- */
	HC05_EXPECT(HC05_SendData(&b, 1), HC05_WRONG_MODE);
	HC05_EXPECT(HC05_ReceiveData(&b, 1, 10), HC05_WRONG_MODE);

	HC05_CHECK(HC05_Test());
	printf(COLOR_GREEN "Errores OK" COLOR_RESET "\r\n");
}

static void HC05_TestModoDatos(void)
{
	uint8_t buf[8];
	uint16_t len;

	/* -- EN (PB10) a bajo + AT+RESET: el módulo rearranca en modo datos.
	 *    Desde aquí los comandos AT deben rechazarse con WRONG_MODE -- */
	printf(COLOR_YELLOW "[Modo datos]" COLOR_RESET "\r\n");
	HC05_CHECK(HC05_EnterDataMode(HC05_DATA_BAUD));
	printf("MCU en modo datos a %lu\r\n", (unsigned long)HC05_DATA_BAUD);
	HC05_EXPECT(HC05_Test(), HC05_WRONG_MODE);
	HC05_EXPECT(HC05_EnterDataMode(HC05_DATA_BAUD), HC05_WRONG_MODE);

	/* -- Recepción por IT: recién reiniciado nadie está conectado; con timeout 0
	 *    no bloquea, y no se puede pedir más de lo que cabe en el buffer circular -- */
	uint32_t t0 = HAL_GetTick();
	HC05_EXPECT(HC05_ReceiveMessage(buf, sizeof(buf), &len, 0U), HC05_TIMEOUT);
	HC05_ASSERT((HAL_GetTick() - t0) <= 1U);
	HC05_ASSERT(len == 0U);
	HC05_EXPECT(HC05_ReceiveData(buf, HC05_RX_BUFFER_SIZE, 0U), HC05_INVALID_PARAM);
	printf(COLOR_GREEN "Modo datos OK" COLOR_RESET "\r\n");
}

/* Eco Bluetooth: cada mensaje recibido se reenvía al teléfono y se muestra por consola; LED (PC13) cambia */
static void HC05_Eco(void)
{
	uint8_t buf[64];
	uint16_t len;
	HC05_Status_t st = HC05_ReceiveMessage(buf, sizeof(buf), &len, 100);

	if (st == HC05_TIMEOUT) { return; }
	if (st != HC05_OK)
	{
		printf(COLOR_RED "RX error %d" COLOR_RESET "\r\n", (int)st);
		return;
	}

	HC05_CHECK(HC05_SendData(buf, len));
	HAL_UART_Transmit(&huart1, buf, len, HAL_MAX_DELAY);
	printf("\r\n");     /* La app del teléfono no envía fin de línea: un mensaje por línea */
	HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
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
