/**
 * @file GC901.h
 *
 * @brief GC901 de referencia con las convenciones de las librerías STM32.
 *
 * @author Daniel Ruiz
 * @date Diciembre 11, 2026
 * @version 0.1.0
 */

#ifndef GC901_H
#define GC901_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"
#include "lcd_fonts.h"
#include <stdint.h>

// ============================================================================
// MACROS Y CONSTANTES GC901
// ============================================================================

/* -- Dimensiones visibles del panel -- */
#define GC901_WIDTH        200U  /**< Ancho visible del panel en píxeles (columnas) */
#define GC901_HEIGHT       200U  /**< Alto visible del panel en píxeles (filas)     */

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================

/**
 * @brief Enumeración para estados de retorno del GC901.
 */
typedef enum {
    GC901_OK               = 0,    /**< Operación exitosa */
    GC901_ERROR            = 1,    /**< Error en la operación */
    GC901_TIMEOUT          = 2,    /**< Timeout en la operación */
    GC901_NOT_INITIALIZED  = 3,    /**< Módulo no inicializado */
    GC901_INVALID_PARAM    = 4     /**< Parámetro inválido */
} GC901_Status_t;

/**
 * @brief Opciones de orientación de pantalla para _Rotate().
 *
 * @warning El orden de los valores debe mantenerse sincronizado con
 *          GC901_OffsetTable (GC901.c), que se indexa con este enum.
 */
typedef enum {
    GC901_Orientation_Portrait_1,    /**< Sin rotación          */
    GC901_Orientation_Portrait_2,    /**< Rotación 180°         */
    GC901_Orientation_Landscape_1,   /**< Rotación 90°          */
    GC901_Orientation_Landscape_2    /**< Rotación 270° (-90°)  */
} GC901_Orientation_t;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa el módulo GC901.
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
 * @return GC901_Status_t Estado de la operación.
 */
GC901_Status_t GC901_Init(SPI_HandleTypeDef* hspi,
                             GPIO_TypeDef* CS_GPIOx, uint16_t CS_Pin,
                             GPIO_TypeDef* DC_GPIOx, uint16_t DC_Pin,
                             GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin);

/**
 * @brief Desinicializa el módulo NV3007, apagando la pantalla y liberando la configuración almacenada.
 *
 * @return NV3007_Status_t Estado de la operación.
 */
GC901_Status_t GC901_DeInit(void);

/**
 * @brief Rota la pantalla y actualiza el ancho/alto internos.
 * 
 * @note La geometría interna solo se actualiza si el comando SPI es exitoso.
 *
 * @param[in] orientation Orientación deseada (GC901_Orientation_t, en pasos de 90°).
 *
 * @return GC901_Status_t Estado de la operación.
 */
GC901_Status_t GC901_Rotate(GC901_Orientation_t orientation);

#ifdef __cplusplus
}
#endif

#endif /* GC901_H */
