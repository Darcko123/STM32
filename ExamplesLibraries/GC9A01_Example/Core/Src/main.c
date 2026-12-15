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
#include "ANSII_Codes.h"
#include "GC9A01.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* -- Geometría del panel redondo: la GRAM es de 240x240 pero solo se ve el círculo
 *    inscrito (GC9A01_IsVisible). Todas las figuras se colocan respecto a su centro -- */
#define GC_CX  ((int16_t)(GC9A01_GetWidth()  / 2))      /**< Columna del centro                         */
#define GC_CY  ((int16_t)(GC9A01_GetHeight() / 2))      /**< Fila del centro                            */
#define GC_R   ((int16_t)(GC9A01_GetWidth()  / 2 - 2))  /**< Radio de trabajo, 2 px dentro del cristal  */
#define GC_S   ((int16_t)(GC_R * 707 / 1000))           /**< Semilado del cuadrado inscrito (R / √2)    */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* La llamada debe devolver exactamente el estado esperado; si no, informa y se detiene */
#define GC9A01_EXPECT(x, st)  do { GC9A01_Status_t s_ = (x); if (s_ != (st)) { \
        printf(COLOR_RED "FALLO linea %d: %s -> %d (esperado %d)" COLOR_RESET "\r\n", \
               __LINE__, #x, (int)s_, (int)(st)); Error_Handler(); } } while (0)
#define GC9A01_CHECK(x)       GC9A01_EXPECT(x, GC9A01_OK)
/* Condición que debe cumplirse; si no, informa y se detiene */
#define GC9A01_ASSERT(c)      do { if (!(c)) { \
        printf(COLOR_RED "FALLO linea %d: %s" COLOR_RESET "\r\n", __LINE__, #c); \
        Error_Handler(); } } while (0)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* Orientación de trabajo (la que deja GC9A01_Init), para restaurarla después de los
 * tests que cambian la rotación */
static GC9A01_Orientation_t Test_Orientation = GC9A01_Orientation_Portrait_1;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static bool Test_RectVisible(int16_t x, int16_t y, int16_t w, int16_t h);
static int16_t Test_FilaVisible(int16_t y, int16_t dy, uint16_t tw, uint16_t th);
static void GC9A01_TestPreInit(void);
static void GC9A01_TestSuite(void);
static void GC9A01_TestVisible(void);
static void GC9A01_TestPixeles(void);
static void GC9A01_TestLineas(void);
static void GC9A01_TestRectangulos(void);
static void GC9A01_TestTriangulos(void);
static void GC9A01_TestElipses(void);
static void GC9A01_TestArc(void);
static void GC9A01_TestBitmap(void);
static void GC9A01_TestPutc(void);
static void GC9A01_TestFonts(void);
static void GC9A01_TestRotacion(void);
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
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN "GC9A01 TEST" COLOR_RESET "\r\n");
  GC9A01_TestPreInit();

  /* La librería no gestiona la retroiluminación: encenderla antes de dibujar */
  printf(COLOR_YELLOW "[Init]" COLOR_RESET "\r\n");
  HAL_GPIO_WritePin(GC_BL_GPIO_Port, GC_BL_Pin, GPIO_PIN_SET);
  GC9A01_CHECK(GC9A01_Init(&hspi2,
                           NV_CS_GPIO_Port, NV_CS_Pin,
                           GC_DC_GPIO_Port, GC_DC_Pin,
                           GC_RESET_GPIO_Port, GC_RESET_Pin));
  GC9A01_Rotate(GC9A01_Orientation_Portrait_2);
  printf(COLOR_GREEN "Init OK" COLOR_RESET "\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  GC9A01_TestSuite();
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
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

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

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GC_BL_GPIO_Port, GC_BL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GC_RESET_Pin|NV_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GC_DC_GPIO_Port, GC_DC_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : GC_BL_Pin */
  GPIO_InitStruct.Pin = GC_BL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GC_BL_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : GC_RESET_Pin */
  GPIO_InitStruct.Pin = GC_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GC_RESET_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : GC_DC_Pin NV_CS_Pin */
  GPIO_InitStruct.Pin = GC_DC_Pin|NV_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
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

/* El área visible es un disco (convexo): un rectángulo se ve entero si se ven sus cuatro esquinas */
static bool Test_RectVisible(int16_t x, int16_t y, int16_t w, int16_t h)
{
	return GC9A01_IsVisible(x, y)         && GC9A01_IsVisible(x + w - 1, y) &&
	       GC9A01_IsVisible(x, y + h - 1) && GC9A01_IsVisible(x + w - 1, y + h - 1);
}

/* Primera fila, partiendo de y y avanzando de dy en dy, en la que un texto de tw x th centrado
 * en horizontal se ve entero. Si no cabe en ninguna, la prueba falla */
static int16_t Test_FilaVisible(int16_t y, int16_t dy, uint16_t tw, uint16_t th)
{
	const int16_t x = ((int16_t)GC9A01_GetWidth() - (int16_t)tw) / 2;

	while (!Test_RectVisible(x, y, tw, th))
	{
		y += dy;
		GC9A01_ASSERT((y >= 0) && (y + th <= GC9A01_GetHeight()));
	}
	return y;
}

static void GC9A01_TestPreInit(void)
{
	/* -- Antes de Init: todo devuelve NOT_INITIALIZED sin tocar el bus; Init con NULL se rechaza -- */
	printf(COLOR_YELLOW "[Pre-Init]" COLOR_RESET "\r\n");
	GC9A01_EXPECT(GC9A01_DeInit(), GC9A01_NOT_INITIALIZED);
	GC9A01_EXPECT(GC9A01_FillScreen(GC9A01_COLOR_RED), GC9A01_NOT_INITIALIZED);
	GC9A01_EXPECT(GC9A01_DrawPixel(0, 0, GC9A01_COLOR_RED), GC9A01_NOT_INITIALIZED);
	GC9A01_EXPECT(GC9A01_Puts(0, 0, "X", &LCD_Font_7x10, GC9A01_COLOR_RED, GC9A01_COLOR_BLACK), GC9A01_NOT_INITIALIZED);
	GC9A01_EXPECT(GC9A01_Init(NULL,
	                          NV_CS_GPIO_Port, NV_CS_Pin,
	                          GC_DC_GPIO_Port, GC_DC_Pin,
	                          GC_RESET_GPIO_Port, GC_RESET_Pin), GC9A01_INVALID_PARAM);
	printf(COLOR_GREEN "Pre-Init OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestSuite(void)
{
	GC9A01_TestVisible();

	GC9A01_TestPixeles();
	HAL_Delay(2000);

	GC9A01_TestLineas();
	HAL_Delay(2000);

	GC9A01_TestRectangulos();
	HAL_Delay(2000);

	GC9A01_TestTriangulos();
	HAL_Delay(2000);

	GC9A01_TestElipses();
	HAL_Delay(2000);

	GC9A01_TestArc();
	HAL_Delay(2000);

	GC9A01_TestBitmap();
	HAL_Delay(2000);

	GC9A01_TestPutc();
	HAL_Delay(2000);

	GC9A01_TestFonts();
	HAL_Delay(2000);

	GC9A01_TestRotacion();
	HAL_Delay(2000);

	printf(COLOR_BOLD COLOR_GREEN "Suite OK, repitiendo..." COLOR_RESET "\r\n");
}

static void GC9A01_TestVisible(void)
{
	const int16_t w = (int16_t)GC9A01_GetWidth();
	const int16_t h = (int16_t)GC9A01_GetHeight();
	uint32_t n = 0;

	printf(COLOR_YELLOW "[IsVisible]" COLOR_RESET "\r\n");

	/* -- Centro y extremos de los dos diámetros: visibles. Esquinas de la GRAM y fuera de ella: no -- */
	GC9A01_ASSERT(GC9A01_IsVisible(GC_CX, GC_CY));
	GC9A01_ASSERT(GC9A01_IsVisible(GC_CX, 0) && GC9A01_IsVisible(GC_CX, h - 1));
	GC9A01_ASSERT(GC9A01_IsVisible(0, GC_CY) && GC9A01_IsVisible(w - 1, GC_CY));
	GC9A01_ASSERT(!GC9A01_IsVisible(0, 0)     && !GC9A01_IsVisible(w - 1, 0));
	GC9A01_ASSERT(!GC9A01_IsVisible(0, h - 1) && !GC9A01_IsVisible(w - 1, h - 1));
	GC9A01_ASSERT(!GC9A01_IsVisible(-1, GC_CY) && !GC9A01_IsVisible(w, GC_CY));
	GC9A01_ASSERT(!GC9A01_IsVisible(GC_CX, -1) && !GC9A01_IsVisible(GC_CX, h));

	/* -- Cuadrado inscrito (lo usan los tests de líneas, rectángulos y bitmaps): sus esquinas
	 *    se ven y 4 px más afuera en diagonal ya no -- */
	GC9A01_ASSERT(Test_RectVisible(GC_CX - GC_S, GC_CY - GC_S, 2 * GC_S + 1, 2 * GC_S + 1));
	GC9A01_ASSERT(!GC9A01_IsVisible(GC_CX - GC_S - 4, GC_CY - GC_S - 4));
	GC9A01_ASSERT(!GC9A01_IsVisible(GC_CX + GC_S + 4, GC_CY + GC_S + 4));

	/* -- Simetría respecto a los dos ejes y área ≈ π·120² = 45239 px (±1 %) -- */
	for (int16_t y = 0; y < h; y++)
	{
		for (int16_t x = 0; x < w; x++)
		{
			if (GC9A01_IsVisible(x, y))
			{
				GC9A01_ASSERT(GC9A01_IsVisible(w - 1 - x, y) && GC9A01_IsVisible(x, h - 1 - y));
				n++;
			}
		}
	}
	printf("Pixeles visibles: %lu de %ld\r\n", (unsigned long)n, (long)w * h);
	GC9A01_ASSERT((n > 44786U) && (n < 45691U));
	printf(COLOR_GREEN "IsVisible OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestPixeles(void)
{
	const int16_t w = (int16_t)GC9A01_GetWidth();
	const int16_t h = (int16_t)GC9A01_GetHeight();

	printf(COLOR_YELLOW "[Pixeles]" COLOR_RESET "\r\n");

	/* -- Rejilla de puntos cada 4 px, solo dentro del círculo visible: DrawPixel en la mitad
	 *    izquierda (blanco), WritePixel en la derecha (amarillo). Debe verse un disco completo -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	for (int16_t y = 0; y < h; y += 4)
	{
		for (int16_t x = 0; x < w / 2; x += 4)
		{
			if (GC9A01_IsVisible(x, y))
			{
				GC9A01_CHECK(GC9A01_DrawPixel(x, y, GC9A01_COLOR_WHITE));
			}
			if (GC9A01_IsVisible(w / 2 + x, y))
			{
				GC9A01_CHECK(GC9A01_WritePixel(w / 2 + x, y, GC9A01_COLOR_YELLOW));
			}
		}
	}

	/* -- Borde visible en rojo: primer y último píxel visible de cada fila y, como el panel es
	 *    cuadrado y el círculo simétrico respecto a la diagonal, de cada columna. Debe verse una
	 *    circunferencia cerrada pegada al cristal; si sale cortada o separada del borde, el
	 *    centro o el radio de GC9A01_IsVisible no coinciden con el panel -- */
	for (int16_t i = 0; i < h; i++)
	{
		int16_t j = 0;
		while ((j < w / 2) && !GC9A01_IsVisible(j, i)) { j++; }
		GC9A01_ASSERT(j < w / 2);
		GC9A01_CHECK(GC9A01_WritePixel(j, i, GC9A01_COLOR_RED));
		GC9A01_CHECK(GC9A01_WritePixel(w - 1 - j, i, GC9A01_COLOR_RED));
		GC9A01_CHECK(GC9A01_WritePixel(i, j, GC9A01_COLOR_RED));
		GC9A01_CHECK(GC9A01_WritePixel(i, h - 1 - j, GC9A01_COLOR_RED));
	}

	/* -- Fuera de la GRAM: se descartan en silencio y devuelven OK -- */
	GC9A01_CHECK(GC9A01_DrawPixel(-1, GC_CY, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_DrawPixel(GC_CX, -1, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_WritePixel(w, GC_CY, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_WritePixel(GC_CX, h, GC9A01_COLOR_RED));
	printf(COLOR_GREEN "Pixeles OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestLineas(void)
{
	const int16_t w  = (int16_t)GC9A01_GetWidth();
	const int16_t h  = (int16_t)GC9A01_GetHeight();
	const int16_t x0 = GC_CX - GC_S, y0 = GC_CY - GC_S;
	const int16_t x1 = GC_CX + GC_S, y1 = GC_CY + GC_S;

	printf(COLOR_YELLOW "[Lineas]" COLOR_RESET "\r\n");

	/* -- Marco del cuadrado inscrito (sus esquinas casi tocan el cristal) con sus dos diagonales,
	 *    y los dos diámetros de borde a borde. La horizontal se traza con w negativo desde la
	 *    derecha: debe cubrir el diámetro entero igual que la vertical -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawRectangle(x0, y0, x1 - x0 + 1, y1 - y0 + 1, GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawLine(x0, y0, x1, y1, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_DrawLine(x0, y1, x1, y0, GC9A01_COLOR_GREEN));
	GC9A01_CHECK(GC9A01_DrawFastHLine(w - 1, GC_CY, -w, GC9A01_COLOR_BLUE));
	GC9A01_CHECK(GC9A01_DrawFastVLine(GC_CX, 0, h, GC9A01_COLOR_YELLOW));
	printf(COLOR_GREEN "Lineas OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestRectangulos(void)
{
	const int16_t x0 = GC_CX - GC_S, y0 = GC_CY - GC_S;
	const int16_t s  = 2 * GC_S + 1;   /* Lado del cuadrado inscrito */
	const int16_t q  = s / 4;

	printf(COLOR_YELLOW "[Rectangulos]" COLOR_RESET "\r\n");

	/* -- Dentro del cuadrado inscrito, de izq. a der.: contorno, relleno, redondeado y redondeado
	 *    relleno. El relleno va en dos mitades: DrawFilledRectangle arriba (rojo) y
	 *    WriteFilledRectangle abajo (naranja), anclado en su esquina inferior derecha con w/h
	 *    negativos. Las dos mitades deben quedar alineadas y sin hueco entre ellas -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawRectangle(x0, y0, q - 4, s, GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawFilledRectangle(x0 + q, y0, q - 4, s / 2, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_WriteFilledRectangle(x0 + 2 * q - 5, y0 + s - 1, -(q - 4), -(s - s / 2), GC9A01_COLOR_ORANGE));
	GC9A01_CHECK(GC9A01_DrawRoundRect(x0 + 2 * q, y0, q - 4, s, 15, GC9A01_COLOR_GREEN));
	GC9A01_CHECK(GC9A01_DrawFilledRoundRect(x0 + 3 * q, y0, s - 3 * q, s, 15, GC9A01_COLOR_BLUE));
	printf(COLOR_GREEN "Rectangulos OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestTriangulos(void)
{
	const int16_t dx = (int16_t)(GC_R * 866 / 1000);   /* R·cos 30° */

	/* Triángulo equilátero inscrito en el círculo de trabajo: arriba, abajo-der., abajo-izq. */
	const int16_t ax = GC_CX,      ay = GC_CY - GC_R;
	const int16_t bx = GC_CX + dx, by = GC_CY + GC_R / 2;
	const int16_t cx = GC_CX - dx, cy = by;

	printf(COLOR_YELLOW "[Triangulos]" COLOR_RESET "\r\n");

	/* -- Contorno: vértices casi tocando el cristal. Relleno: el triángulo invertido de los
	 *    puntos medios; sus vértices deben tocar los lados del contorno (±1 px) sin salirse -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawTriangle(ax, ay, bx, by, cx, cy, GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawFilledTriangle((ax + bx) / 2, (ay + by) / 2,
	                                       (bx + cx) / 2, (by + cy) / 2,
	                                       (cx + ax) / 2, (cy + ay) / 2, GC9A01_COLOR_MAGENTA));
	printf(COLOR_GREEN "Triangulos OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestElipses(void)
{
	printf(COLOR_YELLOW "[Elipses]" COLOR_RESET "\r\n");

	/* -- Relleno: elipse horizontal R x R/2 (cian). Contornos: circunferencia de radio R paralela
	 *    al cristal (debe verse completa) y elipse vertical R/2 x R. Las dos elipses deben tocar
	 *    la circunferencia: la cian por izq./der. y la blanca por arriba/abajo -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawFilledEllipse(GC_CX, GC_CY, GC_R, GC_R / 2, GC9A01_COLOR_CYAN));
	GC9A01_CHECK(GC9A01_DrawEllipse(GC_CX, GC_CY, GC_R, GC_R, GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawEllipse(GC_CX, GC_CY, GC_R / 2, GC_R, GC9A01_COLOR_WHITE));

	/* -- Errores: semiejes negativos -- */
	GC9A01_EXPECT(GC9A01_DrawEllipse(GC_CX, GC_CY, -1, 10, GC9A01_COLOR_RED), GC9A01_INVALID_PARAM);
	GC9A01_EXPECT(GC9A01_DrawFilledEllipse(GC_CX, GC_CY, 10, -1, GC9A01_COLOR_RED), GC9A01_INVALID_PARAM);
	printf(COLOR_GREEN "Elipses OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestArc(void)
{
	const int16_t r2 = GC_R / 2;

	printf(COLOR_YELLOW "[Arcos]" COLOR_RESET "\r\n");

	/* -- Contorno: anillo de R a R/2 de 0° a 270° (horario desde la derecha: der. -> abajo ->
	 *    izq. -> arriba); el cuadrante superior derecho queda abierto. Relleno: ese cuadrante,
	 *    6 px y 10° más adentro por cada lado; debe quedar un margen negro con el contorno -- */
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawArc(GC_CX, GC_CY, GC_R, r2, 0.0f, 270.0f, GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawFilledArc(GC_CX, GC_CY, GC_R - 6, r2 + 6, 280.0f, 350.0f, GC9A01_COLOR_GREEN));

	/* -- Barrido completo (0° y 360°): anillo cerrado en el hueco central, sin aristas radiales -- */
	GC9A01_CHECK(GC9A01_DrawArc(GC_CX, GC_CY, r2 - 10, r2 - 20, 0.0f, 360.0f, GC9A01_COLOR_YELLOW));

	/* -- Errores: radios negativos -- */
	GC9A01_EXPECT(GC9A01_DrawArc(GC_CX, GC_CY, -1, 10, 0.0f, 90.0f, GC9A01_COLOR_RED), GC9A01_INVALID_PARAM);
	GC9A01_EXPECT(GC9A01_DrawFilledArc(GC_CX, GC_CY, 10, -1, 0.0f, 90.0f, GC9A01_COLOR_RED), GC9A01_INVALID_PARAM);
	printf(COLOR_GREEN "Arcos OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestBitmap(void)
{
	const int16_t w = (int16_t)GC9A01_GetWidth();
	const int16_t h = (int16_t)GC9A01_GetHeight();

	/* "F" de 12x12: asimétrica para detectar espejos/rotaciones. Ancho no múltiplo
	 * de 8 -> 2 bytes por fila; los 4 bits de relleno (0x0F) van en 1 a propósito:
	 * si aparecen columnas extra a la derecha de la F, el relleno no se ignora. */
	static const uint8_t bmpF[] = {
		0xFF, 0xFF,
		0xFF, 0xFF,
		0xC0, 0x0F,
		0xC0, 0x0F,
		0xFF, 0x0F,
		0xFF, 0x0F,
		0xC0, 0x0F,
		0xC0, 0x0F,
		0xC0, 0x0F,
		0xC0, 0x0F,
		0xC0, 0x0F,
		0xC0, 0x0F,
	};
	const int16_t bw = 12;
	const int16_t bh = 12;

	/* Esquinas del cuadrado inscrito donde cabe una F entera */
	const int16_t x0 = GC_CX - GC_S, y0 = GC_CY - GC_S;
	const int16_t x1 = GC_CX + GC_S - bw + 1, y1 = GC_CY + GC_S - bh + 1;

	printf(COLOR_YELLOW "[Bitmap]" COLOR_RESET "\r\n");

	/* -- Negro sobre blanco en las 4 esquinas del cuadrado inscrito (casi tocan el cristal) -- */
	GC9A01_ASSERT(Test_RectVisible(x0, y0, bw, bh) && Test_RectVisible(x1, y1, bw, bh));
	GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_WHITE));
	GC9A01_CHECK(GC9A01_DrawBitmap(x0, y0, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(x1, y0, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(x0, y1, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(x1, y1, bmpF, bw, bh, GC9A01_COLOR_BLACK));

	/* -- Recorte: a medio salir de la GRAM por los extremos de los diámetros (izq., arriba,
	 *    der. y abajo), que sí se ven. Debe verse media F en cada uno, sin error -- */
	GC9A01_CHECK(GC9A01_DrawBitmap(-bw / 2, GC_CY - bh / 2, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(GC_CX - bw / 2, -bh / 2, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(w - bw / 2, GC_CY - bh / 2, bmpF, bw, bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(GC_CX - bw / 2, h - bh / 2, bmpF, bw, bh, GC9A01_COLOR_BLACK));

	/* -- Color: rojo sobre un recuadro negro en el centro (los bits en 0 no pintan) -- */
	GC9A01_CHECK(GC9A01_DrawFilledRectangle(GC_CX - bw, GC_CY - bh, 2 * bw, 2 * bh, GC9A01_COLOR_BLACK));
	GC9A01_CHECK(GC9A01_DrawBitmap(GC_CX - bw / 2, GC_CY - bh / 2, bmpF, bw, bh, GC9A01_COLOR_RED));
	printf(COLOR_GREEN "Bitmap OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestPutc(void)
{
	const uint16_t bg = GC9A01_COLOR_BLACK;
	const uint16_t w  = GC9A01_GetWidth();
	const uint16_t h  = GC9A01_GetHeight();
	LCD_FontDef_t* f  = &LCD_Font_11x18;
	const uint16_t fw = f->FontWidth;
	const uint16_t fh = f->FontHeight;

	/* La columna 0 solo se ve cerca de la fila central: ahí cae el salto automático */
	const uint16_t yc = GC_CY - fh / 2;
	/* "ABCDEFGHIJ" centrada, dos celdas por encima del salto */
	const uint16_t xa = GC_CX - 5 * fw;
	const uint16_t ya = yc - 3 * fh;

	printf(COLOR_YELLOW "[Putc]" COLOR_RESET "\r\n");
	GC9A01_ASSERT(Test_RectVisible(xa, ya, 10 * fw, fh));
	GC9A01_ASSERT(Test_RectVisible(0, yc, fw, fh));
	GC9A01_ASSERT(Test_RectVisible(w - fw, yc, fw, fh));
	GC9A01_ASSERT(Test_RectVisible(GC_CX - fw / 2, h - fh, fw, fh));

	/* -- Caracteres sueltos colocados a mano, avanzando FontWidth columnas -- */
	GC9A01_CHECK(GC9A01_FillScreen(bg));
	for (char c = 'A'; c <= 'J'; c++)
	{
		GC9A01_CHECK(GC9A01_Putc(xa + (uint16_t)(c - 'A') * fw, ya, c, f, GC9A01_COLOR_WHITE, bg));
	}

	/* -- Salto automático: la celda no cabe a 3 px del borde derecho -> sale en x = 0, una fila
	 *    más abajo (en la fila central, pegada al borde izquierdo del cristal) -- */
	GC9A01_CHECK(GC9A01_Putc(w - 3, yc - fh, 'W', f, GC9A01_COLOR_YELLOW, bg));

	/* -- Últimas celdas que caben: pegadas al borde derecho (fila central) y al inferior (columna central) -- */
	GC9A01_CHECK(GC9A01_Putc(w - fw, yc, 'Z', f, GC9A01_COLOR_BLACK, GC9A01_COLOR_GREEN));
	GC9A01_CHECK(GC9A01_Putc(GC_CX - fw / 2, h - fh, 'Z', f, GC9A01_COLOR_BLACK, GC9A01_COLOR_GREEN));

	/* -- No imprimibles: se ignoran y devuelven OK sin pintar (no debe verse ningún bloque rojo) -- */
	GC9A01_CHECK(GC9A01_Putc(GC_CX, GC_CY + fh, '\n', f, GC9A01_COLOR_RED, GC9A01_COLOR_RED));
	GC9A01_CHECK(GC9A01_Putc(GC_CX, GC_CY + fh, (char)127, f, GC9A01_COLOR_RED, GC9A01_COLOR_RED));

	/* -- Errores: fuente NULL y celda que se sale 1 px por abajo -- */
	GC9A01_EXPECT(GC9A01_Putc(0, 0, 'X', NULL, GC9A01_COLOR_RED, bg), GC9A01_INVALID_PARAM);
	GC9A01_EXPECT(GC9A01_Putc(GC_CX, h - fh + 1, 'X', f, GC9A01_COLOR_RED, bg), GC9A01_INVALID_PARAM);
	printf(COLOR_GREEN "Putc OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestFonts(void)
{
	const uint16_t bg = GC9A01_COLOR_BLACK;
	const uint16_t w  = GC9A01_GetWidth();
	uint16_t tw, th;
	int16_t  y;

	printf(COLOR_YELLOW "[Fuentes]" COLOR_RESET "\r\n");
	GC9A01_CHECK(GC9A01_FillScreen(bg));

	/* -- Una línea por fuente, centradas en horizontal con GetStringSize. El título va en la
	 *    fila más alta en la que se ve entero -- */
	GC9A01_GetStringSize("GC9A01 TEST", &LCD_Font_16x26, &tw, &th);
	y = Test_FilaVisible(0, 1, tw, th);
	GC9A01_CHECK(GC9A01_Puts((w - tw) / 2, y, "GC9A01 TEST", &LCD_Font_16x26, GC9A01_COLOR_WHITE, bg));
	y += th + 4;

	GC9A01_GetStringSize("Font 11x18", &LCD_Font_11x18, &tw, &th);
	GC9A01_ASSERT(Test_RectVisible((w - tw) / 2, y, tw, th));
	GC9A01_CHECK(GC9A01_Puts((w - tw) / 2, y, "Font 11x18", &LCD_Font_11x18, GC9A01_COLOR_YELLOW, bg));
	y += th + 4;

	GC9A01_GetStringSize("Font 7x10", &LCD_Font_7x10, &tw, &th);
	GC9A01_ASSERT(Test_RectVisible((w - tw) / 2, y, tw, th));
	GC9A01_CHECK(GC9A01_Puts((w - tw) / 2, y, "Font 7x10", &LCD_Font_7x10, GC9A01_COLOR_CYAN, bg));
	y += th + 4;

	/* -- Bloque de 3 líneas: '\n' vuelve a la columna inicial y baja FontHeight + 1 px -- */
	GC9A01_GetStringSize("ABCDEFGHIJKLMNOPQRSTUVWXYZ", &LCD_Font_7x10, &tw, &th);
	GC9A01_ASSERT(Test_RectVisible((w - tw) / 2, y, tw, 3 * (th + 1)));
	GC9A01_CHECK(GC9A01_Puts((w - tw) / 2, y, "ABCDEFGHIJKLMNOPQRSTUVWXYZ\nabcdefghijklmnopqrstuvwxyz\n0123456789 !?#$%&()*+-=",
	                         &LCD_Font_7x10, GC9A01_COLOR_WHITE, bg));

	/* -- "Fin" en la fila más baja en la que se ve entero: verifica GetStringSize y el borde inferior -- */
	GC9A01_GetStringSize("Fin", &LCD_Font_11x18, &tw, &th);
	y = Test_FilaVisible(GC9A01_GetHeight() - th, -1, tw, th);
	GC9A01_CHECK(GC9A01_Puts((w - tw) / 2, y, "Fin", &LCD_Font_11x18, GC9A01_COLOR_BLACK, GC9A01_COLOR_GREEN));
	printf(COLOR_GREEN "Fuentes OK" COLOR_RESET "\r\n");
}

static void GC9A01_TestRotacion(void)
{
	static const GC9A01_Orientation_t orientaciones[] = {
		GC9A01_Orientation_Portrait_1,
		GC9A01_Orientation_Landscape_1,
		GC9A01_Orientation_Portrait_2,
		GC9A01_Orientation_Landscape_2,
	};
	static const char* const nombres[] = { "Portrait 1", "Landscape 1", "Portrait 2", "Landscape 2" };

	printf(COLOR_YELLOW "[Rotacion]" COLOR_RESET "\r\n");

	/* -- En cada orientación: circunferencia pegada al cristal, marca roja en la esquina superior
	 *    izquierda del cuadrado inscrito (lado del origen lógico) y nombre centrado en la fila más
	 *    alta en la que se ve entero. El texto debe leerse derecho y la marca quedar siempre arriba
	 *    a la izquierda; si sale espejado o girado, el MADCTL de esa orientación está mal -- */
	for (uint8_t i = 0; i < 4; i++)
	{
		uint16_t tw, th;

		GC9A01_CHECK(GC9A01_Rotate(orientaciones[i]));
		GC9A01_CHECK(GC9A01_FillScreen(GC9A01_COLOR_NAVY));
		GC9A01_CHECK(GC9A01_DrawEllipse(GC_CX, GC_CY, GC_R, GC_R, GC9A01_COLOR_WHITE));
		GC9A01_CHECK(GC9A01_DrawFilledRectangle(GC_CX - GC_S, GC_CY - GC_S, 12, 12, GC9A01_COLOR_RED));

		GC9A01_GetStringSize(nombres[i], &LCD_Font_11x18, &tw, &th);
		const int16_t y = Test_FilaVisible(0, 1, tw, th);
		GC9A01_CHECK(GC9A01_Puts((GC9A01_GetWidth() - tw) / 2, y, nombres[i], &LCD_Font_11x18,
		                         GC9A01_COLOR_WHITE, GC9A01_COLOR_NAVY));
		HAL_Delay(1500);
	}

	/* Restaura la orientación de trabajo para el resto de los tests */
	GC9A01_CHECK(GC9A01_Rotate(Test_Orientation));
	printf(COLOR_GREEN "Rotacion OK" COLOR_RESET "\r\n");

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
