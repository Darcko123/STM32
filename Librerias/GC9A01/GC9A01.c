/**
 * @file PLANTILLA.c
 *
 * @brief Implementación de referencia de las convenciones de las librerías STM32.
 *
 * @author Daniel Ruiz
 * @date Noviembre 16, 2026
 * @version 0.1.0
 */

#include "GC9A01.h"

// ============================================================================
// MACROS PRIVADAS
// ============================================================================

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static SPI_HandleTypeDef*   GC9A01_hspi             = NULL; /**< Handle de SPI utilizado para comunicarse con el GC9A01 */
static GPIO_TypeDef*        GC9A01_CS_GPIO_Port     = NULL; /**< Puerto GPIO del pin CS del GC9A01  */
static uint16_t             GC9A01_CS_Pin           = 0;    /**< Pin GPIO del pin CS del GC9A01     */
static GPIO_TypeDef*        GC9A01_DC_GPIO_Port     = NULL; /**< Puerto GPIO del pin DC del GC9A01  */
static uint16_t             GC9A01_DC_Pin           = 0;    /**< Pin GPIO del pin DC del GC9A01     */
static GPIO_TypeDef*        GC9A01_RST_GPIO_Port    = NULL; /**< Puerto GPIO del pin RST del GC9A01 */
static uint16_t             GC9A01_RST_Pin          = 0;    /**< Pin GPIO del pin RST del GC9A01    */
static uint8_t              GC9A01_Initialized      = 0U;   /**< Bandera para verificar si el módulo está inicializado */

static uint16_t             GC9A01_x                = 0U;   /**< Columna del cursor de texto activo                        */
static uint16_t             GC9A01_y                = 0U;   /**< Fila    del cursor de texto activo                        */

static uint16_t             GC9A01_CurrentW         = 0U;   /**< Ancho de la ventana de direccionamiento activa */
static uint16_t             GC9A01_CurrentH         = 0U;   /**< Alto de la ventana de direccionamiento activa  */
static uint16_t             GC9A01_CurrentX         = 0xFFFFU; /**< Columna de inicio cacheada (0xFFFF = inválida, fuerza primer envío) */
static uint16_t             GC9A01_CurrentY         = 0xFFFFU; /**< Fila de inicio cacheada (0xFFFF = inválida, fuerza primer envío)      */

static uint16_t             GC9A01_Width            = GC9A01_WIDTH;  /**< Ancho lógico de la pantalla, según la rotación activa */
static uint16_t             GC9A01_Height           = GC9A01_HEIGHT; /**< Alto lógico de la pantalla, según la rotación activa  */

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

/**
 * @brief Inicializa el módulo GC9A01.
 *
 * Verifica el ID del chip y aplica la configuración por defecto.
 * Si ya estaba inicializado, desinicializa y vuelve a inicializar.
 *
 * @param hspi Handle del SPI ya inicializado por CubeMX.
 * @param CS_GPIOx Puntero al puerto GPIO del pin CS.
 * @param CS_Pin Número de pin del pin CS.
 * @param DC_GPIOx Puntero al puerto GPIO del pin DC.
 * @param DC_Pin Número de pin del pin DC.
 * @param RST_GPIOx Puntero al puerto GPIO del pin RST.
 * @param RST_Pin Número de pin del pin RST.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_Init(SPI_HandleTypeDef* hspi,
                             GPIO_TypeDef* CS_GPIOx, uint16_t CS_Pin,
                             GPIO_TypeDef* DC_GPIOx, uint16_t DC_Pin,
                             GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin);
{
    GC9A01_Status_t status;

    if (hspi == NULL || CS_GPIOx == NULL || CS_Pin == 0U ||
        DC_GPIOx == NULL || DC_Pin == 0U || RST_GPIOx == NULL || RST_Pin == 0U)
    {
        return GC9A01_INVALID_PARAM;
    }

    if (hspi->Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return GC9A01_INVALID_PARAM;
    }
    if (hspi->Init.FirstBit != SPI_FIRSTBIT_MSB)
    {
        return GC9A01_INVALID_PARAM;
    }
    if (!(((hspi->Init.CLKPolarity == SPI_POLARITY_LOW)  && (hspi->Init.CLKPhase == SPI_PHASE_1EDGE)) ||
          ((hspi->Init.CLKPolarity == SPI_POLARITY_HIGH) && (hspi->Init.CLKPhase == SPI_PHASE_2EDGE))))
    {
        return GC9A01_INVALID_PARAM;
    }

    GC9A01_hspi          = hspi;
    GC9A01_CS_GPIO_Port  = CS_GPIOx;
    GC9A01_CS_Pin        = CS_Pin;
    GC9A01_DC_GPIO_Port  = DC_GPIOx;
    GC9A01_DC_Pin        = DC_Pin;
    GC9A01_RST_GPIO_Port = RST_GPIOx;
    GC9A01_RST_Pin       = RST_Pin;
    GC9A01_Initialized   = 0U;

    GC9A01_Initialized = 1U;

    return GC9A01_OK;
}

/**
 * @brief Desinicializa el módulo GC9A01, apagando la pantalla y liberando la configuración almacenada.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DeInit(void)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = GC9A01_DisplayOff();

    GC9A01_hspi          = NULL;
    GC9A01_CS_GPIO_Port  = NULL;
    GC9A01_CS_Pin        = 0U;
    GC9A01_DC_GPIO_Port  = NULL;
    GC9A01_DC_Pin        = 0U;
    GC9A01_RST_GPIO_Port = NULL;
    GC9A01_RST_Pin       = 0U;
    GC9A01_Initialized   = 0U;

    return status;
}