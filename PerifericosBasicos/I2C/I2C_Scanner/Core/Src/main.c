/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Escáner del bus I2C en STM32
 *                   Recorre las direcciones de 7 bits válidas (0x08 a 0x77) y
 *                   muestra por USART1 cuáles responden con ACK.
 ******************************************************************************
 * @attention
 * Requiere:
 *  - I2C1 en modo I2C, 100 kHz, 7 bits. Pines: PB6 (SCL), PB7 (SDA)
 *  - Resistencias pull-up a 3.3 V en SCL y SDA (4.7 kOhm típico). Muchos
 *    módulos ya las incluyen
 *  - USART1 en modo Asynchronous, 115200 8N1. Pines: PA9 (TX), PA10 (RX)
 *  - PC13 como GPIO_Output (LED integrado, se enciende con nivel bajo)
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "ANSII_Codes.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define I2C_ADDR_MIN      0x08U   /* 0x00-0x07 y 0x78-0x7F están reservadas por el estándar */
#define I2C_ADDR_MAX      0x77U
#define SCAN_TRIALS       2U      /* Intentos por dirección */
#define SCAN_TIMEOUT_MS   10U     /* Espera máxima por intento */
#define SCAN_PERIOD_MS    5000U   /* Pausa entre escaneos */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/**
 * @brief  Escanea un bus I2C e imprime la tabla de direcciones y el resumen.
 * @param  hi2c Bus a escanear, ya inicializado (p. ej. &hi2c1).
 * @return Número de dispositivos encontrados, o -1 si hi2c es NULL o el bus no
 *         está operativo.
 */
static int I2C_Scan(I2C_HandleTypeDef *hi2c);

/**
 * @brief Informa de un fallo del bus y reinicia su periférico.
 * @param hi2c Bus que ha fallado.
 */
static void I2C_BusFault(I2C_HandleTypeDef *hi2c);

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
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1)
	{
		printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
				"=== Escaner I2C1 (PB6 SCL, PB7 SDA) ===" COLOR_RESET "\r\n\r\n");

		int found = I2C_Scan(&hi2c1);

		/* LED encendido (nivel bajo) si respondió al menos un dispositivo */
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, (found > 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);

		HAL_Delay(SCAN_PERIOD_MS);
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Redirige printf al USART1 (la llama _write en syscalls.c).
 */
int __io_putchar(int ch)
{
	uint8_t c = (uint8_t)ch;
	HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
	return ch;
}

static int I2C_Scan(I2C_HandleTypeDef *hi2c)
{
	if (hi2c == NULL)
	{
		return -1;
	}

	uint8_t found[I2C_ADDR_MAX - I2C_ADDR_MIN + 1U];
	int count = 0;

	printf("     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F");

	for (uint8_t addr = 0x00; addr <= 0x7F; addr++)
	{
		if ((addr % 16U) == 0U)
		{
			printf("\r\n%02X: ", addr);
		}

		if ((addr < I2C_ADDR_MIN) || (addr > I2C_ADDR_MAX))
		{
			printf("   ");   /* Dirección reservada: no se prueba */
			continue;
		}

		/* La HAL espera la dirección de 7 bits desplazada a la izquierda: el bit 0
		 * lo ocupa el bit de lectura/escritura (R/W). */
		HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1),
				SCAN_TRIALS, SCAN_TIMEOUT_MS);

		if (status == HAL_OK)
		{
			printf(COLOR_GREEN "%02X " COLOR_RESET, addr);
			found[count++] = addr;
		}
		else if (status == HAL_ERROR)
		{
			printf("-- ");   /* Sin ACK: no hay ningún dispositivo en esta dirección */
		}
		else
		{
			/* HAL_BUSY o HAL_TIMEOUT: el problema es del bus, no de la dirección */
			I2C_BusFault(hi2c);
			return -1;
		}
	}

	printf("\r\n\r\n");

	if (count == 0)
	{
		printf(COLOR_YELLOW "No se encontraron dispositivos. Revise alimentacion, GND y SCL/SDA."
				COLOR_RESET "\r\n");
		return 0;
	}

	printf("Dispositivos encontrados: %d\r\n", count);
	for (int i = 0; i < count; i++)
	{
		printf("  7 bits: " COLOR_GREEN "0x%02X" COLOR_RESET "  ->  HAL (<< 1): 0x%02X\r\n",
				found[i], found[i] << 1);
	}

	return count;
}

static void I2C_BusFault(I2C_HandleTypeDef *hi2c)
{
	printf("\r\n\r\n" COLOR_RED "ERROR: bus I2C no disponible." COLOR_RESET "\r\n");

	/* El handle no guarda los pines, así que sólo se leen los del I2C1. El nivel
	 * se puede leer aunque el pin esté en función alternativa. */
	if (hi2c->Instance == I2C1)
	{
		printf("SCL=%d, SDA=%d (en reposo ambas deben valer 1)\r\n",
				(int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6),
				(int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
	}

	printf("Revise pull-ups, cableado y cortocircuitos.\r\n");

	/* El flag BUSY puede quedarse activo aunque el bus se libere: se reinicia el
	 * periférico para que el siguiente escaneo empiece limpio. DeInit conserva
	 * hi2c->Init, por lo que se recupera la misma configuración de CubeMX. */
	HAL_I2C_DeInit(hi2c);
	if (HAL_I2C_Init(hi2c) != HAL_OK)
	{
		Error_Handler();
	}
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
