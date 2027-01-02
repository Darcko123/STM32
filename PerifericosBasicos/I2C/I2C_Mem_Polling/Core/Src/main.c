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
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include "ANSII_Codes.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DS3231_ADDRESS      (0x68U << 1)   /* Fija: el DS3231 no tiene pines de dirección */

#define SECONDS_REG         0x00U          /* Primer registro de la fecha y la hora */
#define STATUS_REG          0x0FU
#define STATUS_OSF          (1U << 7)      /* Bit OSF: el reloj estuvo parado */
#define TEMP_MSB_REG        0x11U          /* Primer registro de la temperatura */

#define TIME_LEN            7U             /* s, min, h, día de la semana, día, mes, año */
#define TEMP_LEN            2U             /* Parte entera y fracción */
#define I2C_TIMEOUT_MS      100U           /* Espera máxima por transferencia */
#define SAMPLE_PERIOD_MS    1000U          /* Pausa entre lecturas */

/* Fecha y hora que se escriben si el reloj no está en hora */
#define FORCE_SET_TIME      0              /* 1: escribirlas siempre, en cada arranque */
#define INIT_YEAR           26U            /* 20xx */
#define INIT_MONTH          12U
#define INIT_DAY            30U
#define INIT_HOURS          12U            /* Formato de 24 horas */
#define INIT_MINUTES        0U
#define INIT_SECONDS        0U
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
 * @brief  Lee el registro de estado con Mem_Read y con Transmit/Receive.
 * @param  value Dónde guardar el valor leído.
 * @return HAL_OK si las dos lecturas terminaron bien.
 */
static HAL_StatusTypeDef DS3231_ReadStatus(uint8_t *value);

/**
 * @brief  Escribe la fecha y la hora iniciales (INIT_xxx).
 * @return HAL_OK si el reloj aceptó todos los bytes.
 */
static HAL_StatusTypeDef DS3231_SetTime(void);

/**
 * @brief  Pone el reloj en hora si estuvo parado y borra el bit OSF.
 * @return HAL_OK si el reloj está en hora.
 */
static HAL_StatusTypeDef DS3231_Configure(void);

/**
 * @brief  Lee e imprime la fecha, la hora y la temperatura.
 * @return HAL_OK si las dos ráfagas terminaron bien.
 */
static HAL_StatusTypeDef DS3231_ReadBurst(void);

/**
 * @brief Convierte e imprime los bytes leídos.
 * @param t    Los TIME_LEN bytes leídos a partir de SECONDS_REG.
 * @param temp Los TEMP_LEN bytes leídos a partir de TEMP_MSB_REG.
 */
static void DS3231_PrintBurst(const uint8_t *t, const uint8_t *temp);

/**
 * @brief Informa de un fallo y reinicia el I2C1 si el problema es del bus.
 * @param status Valor devuelto por la operación que falló.
 */
static void I2C_ReportError(HAL_StatusTypeDef status);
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
  bool ready = false;   /* true cuando el reloj responde y está en hora */

  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
      "=== DS3231 por registros (I2C1, polling) ===" COLOR_RESET "\r\n\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_StatusTypeDef status = HAL_OK;

    if (!ready) { status = DS3231_Configure(); }

    if (status == HAL_OK) { status = DS3231_ReadBurst(); }
    if (status != HAL_OK) { I2C_ReportError(status); }

    /* Si algo falla se comprueba de nuevo: el reloj pudo pararse */
    ready = (status == HAL_OK);

    /* LED encendido (nivel bajo) mientras las lecturas sean correctas */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, ready ? GPIO_PIN_RESET : GPIO_PIN_SET);

    HAL_Delay(SAMPLE_PERIOD_MS);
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

static HAL_StatusTypeDef DS3231_ReadStatus(uint8_t *value)
{
  uint8_t reg = STATUS_REG;

  /* Forma 1: Mem_Read envía el número de registro y lee su contenido */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("STATUS (Mem_Read):         0x%02X\r\n", *value);

  /* Forma 2: los mismos dos pasos, hechos a mano */
  status = HAL_I2C_Master_Transmit(&hi2c1, DS3231_ADDRESS, &reg, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  status = HAL_I2C_Master_Receive(&hi2c1, DS3231_ADDRESS, value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("STATUS (Transmit/Receive): 0x%02X\r\n", *value);

  return HAL_OK;
}

/* El DS3231 guarda la fecha y la hora en BCD: 42 se guarda como 0x42 */
static uint8_t DecToBcd(uint8_t dec)
{
  return (uint8_t)(((dec / 10U) << 4) | (dec % 10U));
}

static uint8_t BcdToDec(uint8_t bcd)
{
  return (uint8_t)((bcd >> 4) * 10U + (bcd & 0x0FU));
}

static HAL_StatusTypeDef DS3231_SetTime(void)
{
  /* Escritura con Transmit: el primer byte del buffer es el número de registro.
   * Los demás van a los registros 0x00 a 0x06, uno detrás de otro. */
  uint8_t buf[1U + TIME_LEN] =
  {
    SECONDS_REG,
    DecToBcd(INIT_SECONDS),
    DecToBcd(INIT_MINUTES),
    DecToBcd(INIT_HOURS),     /* Bit 6 a 0: formato de 24 horas */
    1U,                       /* Día de la semana (1-7): no se usa en este ejemplo */
    DecToBcd(INIT_DAY),
    DecToBcd(INIT_MONTH),
    DecToBcd(INIT_YEAR)
  };

  return HAL_I2C_Master_Transmit(&hi2c1, DS3231_ADDRESS, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef DS3231_Configure(void)
{
  uint8_t before, value;

  HAL_StatusTypeDef status = DS3231_ReadStatus(&before);
  if (status != HAL_OK) { return status; }

  if (((before & STATUS_OSF) == 0U) && (FORCE_SET_TIME == 0))
  {
    printf("El reloj ya estaba en hora: no se modifica.\r\n");
    return HAL_OK;
  }

  /* Primero la hora y después OSF: si algo falla en medio, OSF sigue en 1 y se
   * vuelve a intentar */
  status = DS3231_SetTime();
  if (status != HAL_OK) { return status; }

  /* Leer, modificar y escribir: sólo cambia el bit OSF */
  value = (uint8_t)(before & ~STATUS_OSF);
  status = HAL_I2C_Mem_Write(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  /* Releer para comprobar que el reloj aceptó el cambio */
  status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("Hora inicial escrita. STATUS: 0x%02X -> 0x%02X\r\n", before, value);

  if ((value & STATUS_OSF) != 0U)
  {
    printf(COLOR_RED "ERROR: el oscilador del reloj sigue parado." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef DS3231_ReadBurst(void)
{
  uint8_t t[TIME_LEN];
  uint8_t temp[TEMP_LEN];

  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, SECONDS_REG,
      I2C_MEMADD_SIZE_8BIT, t, TIME_LEN, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, TEMP_MSB_REG,
      I2C_MEMADD_SIZE_8BIT, temp, TEMP_LEN, I2C_TIMEOUT_MS);
  if (status == HAL_OK) { DS3231_PrintBurst(t, temp); }

  return status;
}

static void DS3231_PrintBurst(const uint8_t *t, const uint8_t *temp)
{
  /* Las máscaras quitan los bits que no son parte del número: el modo de 12/24
   * horas (bit 6 de la hora) y el cambio de siglo (bit 7 del mes) */
  printf("20%02u-%02u-%02u %02u:%02u:%02u | ",
      BcdToDec(t[6]), BcdToDec(t[5] & 0x1FU), BcdToDec(t[4]),
      BcdToDec(t[2] & 0x3FU), BcdToDec(t[1]), BcdToDec(t[0]));

  /* Parte entera con signo + 2 bits de fracción (0.25 C cada uno), en centésimas */
  int c = (int8_t)temp[0] * 100 + (temp[1] >> 6) * 25;
  printf("Temp %s%d.%02d C\r\n", (c < 0) ? "-" : "", abs(c) / 100, abs(c) % 100);
}

static void I2C_ReportError(HAL_StatusTypeDef status)
{
  uint32_t error = HAL_I2C_GetError(&hi2c1);

  if (status != HAL_BUSY)
  {
    if (error == HAL_I2C_ERROR_NONE)
    {
      return;   /* El bus funcionó: el motivo ya se mostró (oscilador parado) */
    }

    if (error == HAL_I2C_ERROR_AF)
    {
      printf(COLOR_RED "ERROR: el DS3231 no responde (NACK)." COLOR_RESET "\r\n");
      return;
    }
  }

  printf(COLOR_RED "ERROR: fallo del bus I2C (estado %d, error 0x%02lX)." COLOR_RESET "\r\n",
      (int)status, (unsigned long)error);

  /* Igual que en el escáner: se reinicia el periférico para el siguiente intento */
  HAL_I2C_DeInit(&hi2c1);
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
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
