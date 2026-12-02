/**
 * @file W25Q.h
 * @brief Librería para memorias Flash SPI NOR Winbond W25Qxx en STM32.
 *
 * @details Proporciona acceso básico a la familia W25Qxx (W25Q10 … W25Q02)
 *          sobre SPI estándar (modo 0 o modo 3) usando la capa HAL de STM32:
 *          lectura, escritura con ciclo lectura-modificación-borrado y borrado
 *          de sector o de chip completo.
 *
 *          El tipo de chip se detecta automáticamente en W25Q_Init() leyendo
 *          el JEDEC ID (comando 0x9F). En chips de 256 Mb o más se activa el
 *          modo de direccionamiento de 4 bytes para acceder por encima de 16 MB.
 *
 *          Adaptación del driver de referencia LibDriver w25qxx (Shifeng Li,
 *          MIT) al estilo de librería STM32/HAL de este repositorio: se sustituye
 *          la estructura handle + punteros a función por handles HAL estáticos,
 *          y se omiten deliberadamente los modos Dual/Quad SPI y QSPI, que no son
 *          alcanzables con el periférico SPI de la HAL (requieren QUADSPI/OCTOSPI).
 *
 * @author Daniel Ruiz
 * @date Noviembre 30, 2026
 * @version 1.0.0
 */

#ifndef W25Q_H
#define W25Q_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"

#include <stdint.h>
#include <stdbool.h>

// ============================================================================
// MACROS Y CONSTANTES W25Q
// ============================================================================

/* -- Geometría de la memoria --
 *
 * Toda la familia W25Qxx comparte la misma organización interna: páginas de
 * 256 bytes (unidad mínima de programación) y sectores de 4 KB (unidad mínima
 * de borrado). La capacidad total depende del modelo (ver W25Q_Type_t). */
#define W25Q_PAGE_SIZE          256U        /**< Tamaño de página [bytes] - máximo por Page Program */
#define W25Q_SECTOR_SIZE        4096U       /**< Tamaño de sector [bytes] - mínima unidad borrable */

// ----------------------------------------------------------------------------
// Timeouts
// ----------------------------------------------------------------------------

#define W25Q_TIMEOUT_MS                     100U    /**< Timeout HAL por defecto para una transferencia SPI [ms] */

/* -- Timeouts de operaciones internas de la Flash --
 *
 * Son los tiempos máximos del datasheet para que el chip termine la operación
 * (bit BUSY del Status Register 1 vuelve a 0). Redefinibles antes de incluir
 * este archivo si el chip concreto es más lento o más rápido. */
#ifndef W25Q_RESET_TIMEOUT_MS
#define W25Q_RESET_TIMEOUT_MS               1000U           /**< Espera a que el chip quede listo tras el reset */
#endif

#ifndef W25Q_PAGE_PROGRAM_TIMEOUT_MS
#define W25Q_PAGE_PROGRAM_TIMEOUT_MS        3U              /**< Programación de una página - máx. 3 ms */
#endif

#ifndef W25Q_ERASE_4K_TIMEOUT_MS
#define W25Q_ERASE_4K_TIMEOUT_MS            400U            /**< Borrado de sector de 4 KB - máx. 400 ms */
#endif

#ifndef W25Q_ERASE_CHIP_TIMEOUT_MS
#define W25Q_ERASE_CHIP_TIMEOUT_MS          (1000U * 1000U) /**< Borrado completo del chip - máx. 1000 s */
#endif

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================

/**
 * @brief Enumeración para estados de retorno del W25Q.
 */
typedef enum {
    W25Q_OK               = 0,    /**< Operación exitosa */
    W25Q_ERROR            = 1,    /**< Error en la operación */
    W25Q_TIMEOUT          = 2,    /**< Timeout en la operación */
    W25Q_NOT_INITIALIZED  = 3,    /**< Módulo no inicializado */
    W25Q_INVALID_PARAM    = 4     /**< Parámetro inválido (puntero NULL, dirección o longitud fuera de rango) */
} W25Q_Status_t;

/**
 * @brief Modelos soportados de la familia W25Qxx.
 *
 *        El valor es el Manufacturer/Device ID de Winbond (comando 0x90): el byte
 *        alto es el fabricante (0xEF) y el bajo el Device ID. No coincide con el
 *        byte de capacidad del JEDEC ID (0x9F): p. ej. el W25Q128 tiene Device ID
 *        0x17 y capacidad JEDEC 0x18.
 *
 *        W25Q_Init() lee el JEDEC ID y lo traduce a este valor. El byte alto es
 *        siempre 0xEF aunque el chip sea de otro fabricante compatible; el
 *        fabricante real está en W25Q_Info_t::manufacturer_id.
 */
typedef enum {
    W25Q_TYPE_W25Q10  = 0xEF10U,  /**< W25Q10,    1 Mb  (128 KB)   */
    W25Q_TYPE_W25Q20  = 0xEF11U,  /**< W25Q20,    2 Mb  (256 KB)   */
    W25Q_TYPE_W25Q40  = 0xEF12U,  /**< W25Q40,    4 Mb  (512 KB)   */
    W25Q_TYPE_W25Q80  = 0xEF13U,  /**< W25Q80,    8 Mb  (1 MB)     */
    W25Q_TYPE_W25Q16  = 0xEF14U,  /**< W25Q16,   16 Mb  (2 MB)     */
    W25Q_TYPE_W25Q32  = 0xEF15U,  /**< W25Q32,   32 Mb  (4 MB)     */
    W25Q_TYPE_W25Q64  = 0xEF16U,  /**< W25Q64,   64 Mb  (8 MB)     */
    W25Q_TYPE_W25Q128 = 0xEF17U,  /**< W25Q128, 128 Mb  (16 MB)    */
    W25Q_TYPE_W25Q256 = 0xEF18U,  /**< W25Q256, 256 Mb  (32 MB)    */
    W25Q_TYPE_W25Q512 = 0xEF19U,  /**< W25Q512, 512 Mb  (64 MB)    */
    W25Q_TYPE_W25Q01  = 0xEF20U,  /**< W25Q01,    1 Gb  (128 MB)   */
    W25Q_TYPE_W25Q02  = 0xEF21U   /**< W25Q02,    2 Gb  (256 MB)   */
} W25Q_Type_t;

/**
 * @brief Modo de direccionamiento de la memoria.
 *
 *        Con 3 bytes de dirección solo se alcanzan los primeros 16 MB. Los modelos
 *        de 256 Mb en adelante usan 4 bytes para direccionar toda la capacidad.
 */
typedef enum {
    W25Q_ADDRESS_MODE_3_BYTE = 0x00,  /**< Direcciones de 3 bytes (hasta 16 MB) */
    W25Q_ADDRESS_MODE_4_BYTE = 0x01   /**< Direcciones de 4 bytes (>= W25Q256)  */
} W25Q_AddressMode_t;

/**
 * @brief Información del chip detectado en W25Q_Init().
 */
typedef struct {
    W25Q_Type_t        type;             /**< Modelo detectado a partir del JEDEC ID          */
    uint8_t            manufacturer_id;  /**< ID de fabricante (0xEF Winbond, 0x85 PUYA...)  */
    uint8_t            memory_type;      /**< Byte de tipo de memoria del JEDEC ID            */
    uint8_t            capacity_code;    /**< Byte de capacidad del JEDEC ID                  */
    uint32_t           capacity_bytes;   /**< Capacidad total [bytes]                         */
    uint32_t           sector_count;     /**< Número de sectores de 4 KB                      */
    uint32_t           page_count;       /**< Número de páginas de 256 bytes                  */
    W25Q_AddressMode_t address_mode;     /**< Modo de direccionamiento activo                 */
} W25Q_Info_t;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa el driver W25Q y detecta el chip conectado.
 *
 *        Guarda los handles, hace un reset por software, lee el JEDEC ID para
 *        identificar el modelo y selecciona el modo de direccionamiento adecuado
 *        (4 bytes automáticamente en modelos de 256 Mb o más).
 *
 * @param[in] hspi     Puntero al handle de SPI usado para hablar con la memoria.
 * @param[in] cs_port  Puerto GPIO del pin /CS (Chip Select).
 * @param[in] cs_pin   Número de pin GPIO para /CS.
 * @return W25Q_Status_t
 *         - W25Q_OK             si la inicialización fue exitosa.
 *         - W25Q_ERROR          si el chip no responde, el ID leído no es válido o
 *                               no confirma el modo de 4 bytes (>= W25Q256).
 *         - W25Q_TIMEOUT        si la memoria no queda lista dentro del timeout.
 *         - W25Q_INVALID_PARAM  si @p hspi o @p cs_port son NULL.
 */
W25Q_Status_t W25Q_Init(SPI_HandleTypeDef* hspi, GPIO_TypeDef* cs_port, uint16_t cs_pin);

/**
 * @brief Desinicializa el driver W25Q liberando la configuración almacenada.
 *
 *        Deja la memoria en Deep Power-Down (0xB9) para minimizar el consumo.
 *        W25Q_Init() la despierta de nuevo con 0xAB.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si se desinicializó correctamente.
 *         - W25Q_NOT_INITIALIZED  si el módulo no está inicializado.
 */
W25Q_Status_t W25Q_DeInit(void);

/**
 * @brief Obtiene la información del chip detectado durante la inicialización.
 *
 * @param[out] info Puntero a la estructura donde se guardarán los datos del chip.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la operación fue exitosa.
 *         - W25Q_INVALID_PARAM    si @p info es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetInfo(W25Q_Info_t* info);

/**
 * @brief Lee datos de la memoria con el comando de lectura normal (0x03).
 *
 *        La lectura puede cruzar límites de página y sector sin restricciones.
 *
 * @param[in]  addr Dirección inicial de lectura.
 * @param[out] data Puntero al buffer destino.
 * @param[in]  len  Número de bytes a leer.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si la memoria seguía ocupada por una operación anterior.
 *         - W25Q_INVALID_PARAM    si @p data es NULL o el rango excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_Read(uint32_t addr, uint8_t* data, uint32_t len);

/**
 * @brief Escribe datos en cualquier dirección, gestionando el borrado automáticamente.
 *
 *        Para cada sector afectado hace el ciclo completo lectura-modificación-
 *        borrado-escritura, de modo que el llamante no tiene que alinear la
 *        dirección ni borrar previamente. Si el tramo destino ya está borrado
 *        (0xFF) se programa directamente sin borrar el sector.
 *
 * @warning Si la función devuelve un error, el contenido del rango escrito y
 *          del resto del sector afectado queda indefinido: el sector pudo
 *          borrarse sin llegar a reescribirse. No se informa de cuántos bytes
 *          se escribieron.
 *
 * @note    SPI no tiene confirmación de recepción: W25Q_OK indica que los
 *          comandos se enviaron y la memoria terminó, no que los datos
 *          quedaran grabados. Con el chip desconectado y MISO sin pull-up se
 *          puede obtener W25Q_OK. Si los datos son críticos, verificar con
 *          W25Q_Read() tras escribir.
 *
 * @param[in] addr Dirección inicial de escritura.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la escritura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI o el borrado.
 *         - W25Q_TIMEOUT          si alguna operación interna excedió su timeout.
 *         - W25Q_INVALID_PARAM    si @p data es NULL o el rango excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_Write(uint32_t addr, const uint8_t* data, uint32_t len);

/**
 * @brief Programa datos sin leer ni borrar el sector previamente.
 *
 *        Trocea la escritura en páginas de 256 bytes y la envía directamente.
 *        Mucho más rápida que W25Q_Write(), que lee el sector completo (4 KB)
 *        en cada llamada. Pensada para zonas que el usuario ya borró: logs,
 *        buffers circulares o cargas de datos por bloques.
 *
 * @warning La zona destino debe estar borrada (0xFF). Programar solo puede
 *          pasar bits de 1 a 0, así que sobre datos previos el resultado es el
 *          AND bit a bit de lo antiguo y lo nuevo, y la función devuelve W25Q_OK.
 *          Borrar antes con W25Q_EraseSector4K() o W25Q_EraseChip().
 *
 * @param[in] addr Dirección inicial de escritura.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la escritura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si la programación de alguna página excedió su timeout.
 *         - W25Q_INVALID_PARAM    si @p data es NULL o el rango excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_WriteNoErase(uint32_t addr, const uint8_t* data, uint32_t len);

/**
 * @brief Borra el sector de 4 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del sector a borrar.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el borrado fue exitoso.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si el borrado excedió W25Q_ERASE_4K_TIMEOUT_MS.
 *         - W25Q_INVALID_PARAM    si la dirección excede la capacidad del chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseSector4K(uint32_t addr);

/**
 * @brief Borra el chip completo.
 *
 * @note  Operación muy larga (hasta varios minutos según el modelo). La función
 *        bloquea hasta que la memoria queda lista o vence W25Q_ERASE_CHIP_TIMEOUT_MS.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el borrado fue exitoso.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si el borrado excedió W25Q_ERASE_CHIP_TIMEOUT_MS.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseChip(void);

#ifdef __cplusplus
}
#endif

#endif /* W25Q_H */
