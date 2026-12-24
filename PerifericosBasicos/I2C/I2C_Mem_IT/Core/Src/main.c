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
typedef enum
{
  XFER_IDLE,    /* Sin transferencia en curso */
  XFER_BUSY,    /* La HAL está leyendo en segundo plano */
  XFER_DONE,    /* Ráfaga completa: hay datos nuevos */
  XFER_ERROR    /* La transferencia falló */
} XferState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_ADDRESS     (0x68U << 1)   /* AD0 a GND. Con AD0 a 3.3 V: (0x69U << 1) */
#define MPU6050_ID          0x68U          /* Valor esperado en WHO_AM_I */

#define GYRO_CONFIG_REG     0x1BU
#define ACCEL_XOUT_H_REG    0x3BU          /* Primer registro de la ráfaga */
#define PWR_MGMT_1_REG      0x6BU
#define PWR_MGMT_1_SLEEP    (1U << 6)      /* Bit SLEEP de PWR_MGMT_1 */
#define WHO_AM_I_REG        0x75U

#define BURST_LEN           14U            /* Acelerómetro (6) + temperatura (2) + giroscopio (6) */
#define I2C_TIMEOUT_MS      100U           /* Espera máxima por transferencia */
#define SAMPLE_PERIOD_MS    500U           /* Pausa entre lecturas */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static volatile XferState_t xfer = XFER_IDLE;   /* La modifican los callbacks */
static uint8_t burst[BURST_LEN];                /* La interrupción escribe aquí */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
/**
 * @brief  Lee WHO_AM_I con Mem_Read y con Transmit/Receive, y comprueba el valor.
 * @return HAL_OK si el dispositivo es un MPU6050.
 */
static HAL_StatusTypeDef MPU_ReadID(void);

/**
 * @brief  Saca al sensor del modo sleep y selecciona +-250 dps y +-2 g.
 * @return HAL_OK si el sensor aceptó la configuración.
 */
static HAL_StatusTypeDef MPU_Configure(void);

/**
 * @brief  Inicia la lectura de la ráfaga en segundo plano, sin esperar los datos.
 * @return HAL_OK si la lectura se inició. El resultado llega por callback (ver xfer).
 */
static HAL_StatusTypeDef MPU_StartBurst(void);

/**
 * @brief Convierte e imprime una ráfaga completa.
 * @param d Los BURST_LEN bytes leídos a partir de ACCEL_XOUT_H.
 */
static void MPU_PrintBurst(const uint8_t *d);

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
  bool     ready   = false;   /* true cuando el sensor está identificado y configurado */
  uint32_t t_start = 0;       /* Instante en que se inició la última lectura */
  uint32_t loops   = 0;       /* Vueltas del bucle durante la transferencia */

  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
      "=== MPU6050 por registros (I2C1, interrupciones) ===" COLOR_RESET "\r\n\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HAL_StatusTypeDef status = HAL_OK;

    if (!ready)
    {
      /* Se ejecuta una vez al arrancar y después de cada fallo: puede ser bloqueante */
      status = MPU_ReadID();
      if (status == HAL_OK) { status = MPU_Configure(); }

      ready = (status == HAL_OK);
      xfer = XFER_IDLE;
      t_start = HAL_GetTick();
    }
    else
    {
      switch (xfer)
      {
        case XFER_IDLE:
          if ((HAL_GetTick() - t_start) >= SAMPLE_PERIOD_MS)
          {
            t_start = HAL_GetTick();
            loops = 0;
            status = MPU_StartBurst();   /* Regresa sin esperar los datos */
          }
          break;

        case XFER_BUSY:
          loops++;
          /* Las funciones _IT no tienen Timeout: hay que controlarlo aquí */
          if ((HAL_GetTick() - t_start) > I2C_TIMEOUT_MS) { status = HAL_BUSY; }
          break;

        case XFER_DONE:
          xfer = XFER_IDLE;
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* LED encendido */
          printf("Vueltas: %5lu | ", (unsigned long)loops);
          MPU_PrintBurst(burst);
          break;

        case XFER_ERROR:
          status = HAL_ERROR;
          break;
      }
    }

    if (status != HAL_OK)
    {
      I2C_ReportError(status);
      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);         /* LED apagado */
      ready = false;
      HAL_Delay(SAMPLE_PERIOD_MS);
    }

    /* Aquí puede ejecutarse cualquier otra tarea que no bloquee */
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

static HAL_StatusTypeDef MPU_ReadID(void)
{
  uint8_t reg = WHO_AM_I_REG;
  uint8_t id = 0;

  /* Forma 1: Mem_Read envía el número de registro y lee su contenido */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, WHO_AM_I_REG,
      I2C_MEMADD_SIZE_8BIT, &id, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("WHO_AM_I (Mem_Read):         0x%02X\r\n", id);

  /* Forma 2: los mismos dos pasos, hechos a mano */
  id = 0;
  status = HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDRESS, &reg, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  status = HAL_I2C_Master_Receive(&hi2c1, MPU6050_ADDRESS, &id, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("WHO_AM_I (Transmit/Receive): 0x%02X\r\n", id);

  if (id != MPU6050_ID)
  {
    printf(COLOR_RED "ERROR: el dispositivo no se identifica como MPU6050." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}

static HAL_StatusTypeDef MPU_Configure(void)
{
  uint8_t before, value;

  /* Leer, modificar y escribir: sólo cambia el bit SLEEP */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &before, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  value = (uint8_t)(before & ~PWR_MGMT_1_SLEEP);
  status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  /* Releer para comprobar que el sensor aceptó el cambio */
  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("PWR_MGMT_1: 0x%02X -> 0x%02X\r\n", before, value);

  if ((value & PWR_MGMT_1_SLEEP) != 0U)
  {
    printf(COLOR_RED "ERROR: el sensor sigue en modo sleep." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  /* Escritura con Transmit: el primer byte del buffer es el número de registro.
   * GYRO_CONFIG (0x1B) y ACCEL_CONFIG (0x1C) son consecutivos: +-250 dps y +-2 g */
  uint8_t config[] = { GYRO_CONFIG_REG, 0x00, 0x00 };
  status = HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDRESS, config, sizeof(config),
      I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  HAL_Delay(50);   /* Arranque del giroscopio al salir de sleep (30 ms típico) */
  return HAL_OK;
}

static HAL_StatusTypeDef MPU_StartBurst(void)
{
  /* Antes de iniciar: así no se borra el resultado si la interrupción llega enseguida */
  xfer = XFER_BUSY;

  return HAL_I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDRESS, ACCEL_XOUT_H_REG,
      I2C_MEMADD_SIZE_8BIT, burst, BURST_LEN);
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1) { xfer = XFER_DONE; }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1) { xfer = XFER_ERROR; }
}

/* El MPU6050 envía primero el byte alto de cada valor */
static int16_t ToInt16(const uint8_t *p)
{
  return (int16_t)((p[0] << 8) | p[1]);
}

static void MPU_PrintBurst(const uint8_t *d)
{
  /* +-2 g: 16384 LSB/g. Se multiplica por 1000 para mostrar mg sin usar float */
  printf("Accel [mg] X=%5d Y=%5d Z=%5d | ",
      ToInt16(&d[0]) * 1000 / 16384,
      ToInt16(&d[2]) * 1000 / 16384,
      ToInt16(&d[4]) * 1000 / 16384);

  /* +-250 dps: 131 LSB/dps */
  printf("Gyro [mdps] X=%7d Y=%7d Z=%7d | ",
      ToInt16(&d[8]) * 1000 / 131,
      ToInt16(&d[10]) * 1000 / 131,
      ToInt16(&d[12]) * 1000 / 131);

  /* Temp = RAW / 340 + 36.53, en centésimas de grado */
  int temp = ToInt16(&d[6]) * 100 / 340 + 3653;
  printf("Temp %s%d.%02d C\r\n", (temp < 0) ? "-" : "", abs(temp) / 100, abs(temp) % 100);
}

static void I2C_ReportError(HAL_StatusTypeDef status)
{
  uint32_t error = HAL_I2C_GetError(&hi2c1);

  if (status != HAL_BUSY)
  {
    if (error == HAL_I2C_ERROR_NONE)
    {
      return;   /* El bus funcionó: el motivo ya se mostró (ID o modo sleep) */
    }

    if (error == HAL_I2C_ERROR_AF)
    {
      printf(COLOR_RED "ERROR: el MPU6050 no responde (NACK)." COLOR_RESET "\r\n");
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
