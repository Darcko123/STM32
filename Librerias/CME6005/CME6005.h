/**
 * @file CME6005.h
 *
 * @brief Librería para decodificación de la señal WWVB (60 kHz) mediante el
 *        receptor CME6005 en microcontroladores STM32 con HAL.
 *
 *        El módulo WVB-0860N-03A expone cuatro pines:
 *          - GND  : Tierra
 *          - VCC  : Alimentación (1.1 - 3.3 V)
 *          - PON  : Power ON activo en LOW (LOW = encendido, HIGH = apagado)
 *          - NTCO : Salida demodulada invertida (HIGH = portadora caída,
 *                   LOW = portadora en nivel normal). Polaridad pendiente
 *                   de verificar en hardware (ver BUGS.md #7).
 *
 *        Esquema de modulación WWVB (NIST, Fort Collins CO, 60 kHz):
 *          - Pulso 200 ms → bit "0"
 *          - Pulso 500 ms → bit "1"
 *          - Pulso 800 ms → marcador de posición / referencia de trama
 *
 *        La decodificación se basa en interrupciones GPIO (ambos flancos de
 *        NTCO) y HAL_GetTick() para la medición de tiempo. El pin NTCO lo
 *        configura CubeMX como EXTI; el usuario debe llamar a
 *        CME6005_NTCO_RisingEdgeCallback() y CME6005_NTCO_FallingEdgeCallback()
 *        desde su HAL_GPIO_EXTI_Callback().
 *
 * @author Daniel Ruiz
 * @date   Diciembre 02, 2026
 * @version 2.0.0
 */

#ifndef CME6005_H
#define CME6005_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"
#include <stdint.h>

// ============================================================================
// MACROS Y CONSTANTES CME6005
// ============================================================================

#define CME6005_FRAME_BITS              60U     /**< Bits por trama WWVB (1 trama = 1 minuto) */

#ifndef CME6005_BIT0_THRESHOLD_MS
#define CME6005_BIT0_THRESHOLD_MS       350U    /**< Umbral superior de un bit "0" (nominal 200 ms) */
#endif

#ifndef CME6005_BIT1_THRESHOLD_MS
#define CME6005_BIT1_THRESHOLD_MS       650U    /**< Umbral superior de un bit "1" (nominal 500 ms) */
#endif

#ifndef CME6005_PULSE_MIN_MS
#define CME6005_PULSE_MIN_MS            100U    /**< Pulsos más cortos se consideran ruido (calibrable en campo) */
#endif

#ifndef CME6005_PULSE_MAX_MS
#define CME6005_PULSE_MAX_MS            1000U   /**< Pulsos más largos indican señal perdida (nominal marcador 800 ms) */
#endif

#ifndef CME6005_POWER_ON_DELAY_MS
#define CME6005_POWER_ON_DELAY_MS       2000U   /**< Espera tras PON = LOW (típico 0.5 s, máx 2 s según datasheet) */
#endif

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================

/**
 * @brief Enumeración para estados de retorno del CME6005.
 */
typedef enum {
    CME6005_OK               = 0,    /**< Operación exitosa */
    CME6005_ERROR            = 1,    /**< Error en la operación */
    CME6005_TIMEOUT          = 2,    /**< Timeout en la operación */
    CME6005_NOT_INITIALIZED  = 3,    /**< Módulo no inicializado */
    CME6005_INVALID_PARAM    = 4,    /**< Parámetro inválido */
    CME6005_NOT_READY        = 5,    /**< Trama aún no disponible */
    CME6005_FRAME_ERROR      = 6     /**< Trama descartada (valores fuera de rango) */
} CME6005_Status_t;

/**
 * @brief Fecha y hora decodificadas de una trama WWVB.
 */
typedef struct {
    uint8_t  minutos;               /**< Minutos (0 - 59) */
    uint8_t  horas;                 /**< Horas en UTC (0 - 23) */
    uint16_t dia_del_anio;          /**< Día del año (1 - 366) */
    uint8_t  anio;                  /**< Últimos dos dígitos del año (00 - 99) */
    uint8_t  dst;                   /**< Bits DST: bit1 = bit 57 WWVB, bit0 = bit 58 */
    uint8_t  anio_bisiesto;         /**< 1 = año bisiesto */
    uint8_t  segundo_intercalar;    /**< 1 = segundo intercalar al final del mes */
    int8_t   correccion_ut1;        /**< Corrección UT1 en décimas de segundo */
} CME6005_Tiempo_t;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa el módulo CME6005.
 *
 * El pin PON debe estar configurado como salida por MX_GPIO_Init(). Deja el
 * módulo apagado (PON = HIGH). Si ya estaba inicializado, desinicializa y
 * vuelve a inicializar. Si los parámetros son inválidos no modifica el estado.
 *
 * @param pon_port Puerto GPIO conectado a PON (ej. GPIOB).
 * @param pon_pin  Pin GPIO conectado a PON (ej. GPIO_PIN_0).
 *
 * @return CME6005_OK si la inicialización fue exitosa.
 * @return CME6005_INVALID_PARAM si pon_port es NULL.
 */
CME6005_Status_t CME6005_Init(GPIO_TypeDef* pon_port, uint16_t pon_pin);

/**
 * @brief Desinicializa el módulo CME6005.
 *
 * Apaga el receptor (PON = HIGH), descarta cualquier trama pendiente e ignora
 * los flancos de NTCO hasta el siguiente CME6005_Init().
 *
 * @return CME6005_OK si se desinicializó correctamente.
 * @return CME6005_NOT_INITIALIZED si el módulo no está inicializado.
 */
CME6005_Status_t CME6005_DeInit(void);

/**
 * @brief Enciende el receptor (PON = LOW) e inicia la sincronización.
 *
 * Bloquea CME6005_POWER_ON_DELAY_MS con HAL_Delay() para garantizar la
 * estabilización interna del CME6005. Descarta cualquier trama pendiente.
 *
 * @return CME6005_OK si el receptor se encendió.
 * @return CME6005_NOT_INITIALIZED si el módulo no está inicializado.
 */
CME6005_Status_t CME6005_PowerOn(void);

/**
 * @brief Apaga el receptor (PON = HIGH). Los flancos de NTCO se ignoran.
 *
 * @return CME6005_OK si el receptor se apagó.
 * @return CME6005_NOT_INITIALIZED si el módulo no está inicializado.
 */
CME6005_Status_t CME6005_PowerDown(void);

/**
 * @brief Reinicia la sincronización sin apagar el receptor.
 *
 * Descarta la trama en curso y vuelve a buscar dos marcadores consecutivos.
 * Útil para forzar una nueva sincronización tras un error.
 *
 * @return CME6005_OK si se reinició la sincronización.
 * @return CME6005_NOT_INITIALIZED si el módulo no está inicializado.
 */
CME6005_Status_t CME6005_Reset(void);

/**
 * @brief Callback de flanco de subida de NTCO (portadora cae).
 *
 * Llamar desde HAL_GPIO_EXTI_Callback() cuando NTCO sube. Se ignora si el
 * módulo no está inicializado o está apagado.
 */
void CME6005_NTCO_RisingEdgeCallback(void);

/**
 * @brief Callback de flanco de bajada de NTCO (portadora se restaura).
 *
 * Llamar desde HAL_GPIO_EXTI_Callback() cuando NTCO baja. Se ignora si el
 * módulo no está inicializado o está apagado.
 */
void CME6005_NTCO_FallingEdgeCallback(void);

/**
 * @brief Indica si hay una trama decodificada disponible.
 *
 * @return 1 si hay trama lista (obtenerla con CME6005_GetTime()), 0 si no la
 *         hay o el módulo no está inicializado.
 */
uint8_t CME6005_IsFrameReady(void);

/**
 * @brief Copia el tiempo decodificado y consume la trama.
 *
 * Tras consumirla, CME6005_IsFrameReady() vuelve a 0. La recepción continúa
 * sin perder sincronía; la siguiente trama queda lista al terminar el minuto.
 *
 * @param[out] tiempo Puntero a la estructura donde se copiará el tiempo.
 *
 * @return CME6005_OK si había trama lista y se copió.
 * @return CME6005_INVALID_PARAM si tiempo es NULL (la trama no se consume).
 * @return CME6005_NOT_INITIALIZED si el módulo no está inicializado.
 * @return CME6005_NOT_READY si aún no hay trama decodificada.
 * @return CME6005_FRAME_ERROR si la última trama se descartó por valores fuera
 *         de rango (se reporta una sola vez; la recepción continúa).
 */
CME6005_Status_t CME6005_GetTime(CME6005_Tiempo_t* tiempo);

#ifdef __cplusplus
}
#endif

#endif /* CME6005_H */
