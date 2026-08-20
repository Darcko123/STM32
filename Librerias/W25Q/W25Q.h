/**
 * @file W25Q.h
 * @brief Librería para memorias Flash SPI NOR Winbond W25Qxx en STM32.
 *
 * @details Proporciona acceso completo a la familia W25Qxx (W25Q10 … W25Q02)
 *          sobre SPI estándar (modo 0 o modo 3) usando la capa HAL de STM32.
 *          Incluye lectura, escritura por página, escritura de alto nivel con
 *          ciclo lectura-modificación-borrado, borrado de sector/bloque/chip,
 *          registros de estado, registros de seguridad, bloqueo de bloques,
 *          identificación (JEDEC / Unique ID / SFDP) y control de energía.
 *
 *          El tipo de chip se detecta automáticamente en W25Q_Init() leyendo
 *          el JEDEC ID (comando 0x9F). En chips de 256 Mb o más se soporta el
 *          modo de direccionamiento de 4 bytes para acceder por encima de 16 MB.
 *
 *          Adaptación del driver de referencia LibDriver w25qxx (Shifeng Li,
 *          MIT) al estilo de librería STM32/HAL de este repositorio: se sustituye
 *          la estructura handle + punteros a función por handles HAL estáticos,
 *          y se omiten deliberadamente los modos Dual/Quad SPI y QSPI, que no son
 *          alcanzables con el periférico SPI de la HAL (requieren QUADSPI/OCTOSPI).
 *
 * @author Daniel Ruiz
 * @date Agosto 19, 2026
 * @version 0.1.0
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
#define W25Q_BLOCK_32K_SIZE     32768U      /**< Tamaño de bloque de 32 KB [bytes] */
#define W25Q_BLOCK_64K_SIZE     65536U      /**< Tamaño de bloque de 64 KB [bytes] */

/** Límite del direccionamiento de 3 bytes: 16 MB. Por encima hace falta modo de 4 bytes. */
#define W25Q_3BYTE_ADDR_LIMIT   0x1000000UL

// ----------------------------------------------------------------------------
// Timeouts
// ----------------------------------------------------------------------------

#define W25Q_TIMEOUT_MS                     100U    /**< Timeout HAL por defecto para una transferencia SPI [ms] */

/* -- Timeouts de operaciones internas de la Flash --
 *
 * Son los tiempos máximos del datasheet para que el chip termine la operación
 * (bit BUSY del Status Register 1 vuelve a 0). Redefinibles antes de incluir
 * este archivo si el chip concreto es más lento o más rápido. */
#ifndef W25Q_WRITE_STATUS_TIMEOUT_MS
#define W25Q_WRITE_STATUS_TIMEOUT_MS        1000U           /**< Escritura de registro de estado - máx. 1000 ms */
#endif

#ifndef W25Q_PAGE_PROGRAM_TIMEOUT_MS
#define W25Q_PAGE_PROGRAM_TIMEOUT_MS        3U              /**< Programación de una página - máx. 3 ms */
#endif

#ifndef W25Q_ERASE_4K_TIMEOUT_MS
#define W25Q_ERASE_4K_TIMEOUT_MS            400U            /**< Borrado de sector de 4 KB - máx. 400 ms */
#endif

#ifndef W25Q_ERASE_32K_TIMEOUT_MS
#define W25Q_ERASE_32K_TIMEOUT_MS           1600U           /**< Borrado de bloque de 32 KB - máx. 1600 ms */
#endif

#ifndef W25Q_ERASE_64K_TIMEOUT_MS
#define W25Q_ERASE_64K_TIMEOUT_MS           2000U           /**< Borrado de bloque de 64 KB - máx. 2000 ms */
#endif

#ifndef W25Q_ERASE_CHIP_TIMEOUT_MS
#define W25Q_ERASE_CHIP_TIMEOUT_MS          (1000U * 1000U) /**< Borrado completo del chip - máx. 1000 s */
#endif

#ifndef W25Q_ERASE_SECURITY_TIMEOUT_MS
#define W25Q_ERASE_SECURITY_TIMEOUT_MS      100U            /**< Borrado de registro de seguridad - máx. 100 ms */
#endif

#ifndef W25Q_PROGRAM_SECURITY_TIMEOUT_MS
#define W25Q_PROGRAM_SECURITY_TIMEOUT_MS    3U              /**< Programación de registro de seguridad - máx. 3 ms */
#endif

// ----------------------------------------------------------------------------
// Comandos W25Qxx (subconjunto alcanzable por SPI estándar de 1 línea)
// ----------------------------------------------------------------------------

#define W25Q_CMD_WRITE_ENABLE               0x06U   /**< Habilita escritura (pone el latch WEL a 1)      */
#define W25Q_CMD_VOLATILE_SR_WRITE_ENABLE   0x50U   /**< Habilita escritura volátil de registros de estado */
#define W25Q_CMD_WRITE_DISABLE              0x04U   /**< Deshabilita escritura (limpia WEL)              */
#define W25Q_CMD_READ_STATUS_REG1           0x05U   /**< Lee el registro de estado 1                     */
#define W25Q_CMD_READ_STATUS_REG2           0x35U   /**< Lee el registro de estado 2                     */
#define W25Q_CMD_READ_STATUS_REG3           0x15U   /**< Lee el registro de estado 3                     */
#define W25Q_CMD_WRITE_STATUS_REG1          0x01U   /**< Escribe el registro de estado 1                 */
#define W25Q_CMD_WRITE_STATUS_REG2          0x31U   /**< Escribe el registro de estado 2                 */
#define W25Q_CMD_WRITE_STATUS_REG3          0x11U   /**< Escribe el registro de estado 3                 */
#define W25Q_CMD_READ_DATA                  0x03U   /**< Lectura normal (sin ciclos dummy)               */
#define W25Q_CMD_FAST_READ                  0x0BU   /**< Lectura rápida (1 byte dummy)                   */
#define W25Q_CMD_PAGE_PROGRAM               0x02U  /**< Programa hasta 256 bytes en una página          */
#define W25Q_CMD_SECTOR_ERASE_4K            0x20U   /**< Borra un sector de 4 KB                         */
#define W25Q_CMD_BLOCK_ERASE_32K            0x52U   /**< Borra un bloque de 32 KB                        */
#define W25Q_CMD_BLOCK_ERASE_64K            0xD8U   /**< Borra un bloque de 64 KB                        */
#define W25Q_CMD_CHIP_ERASE                 0xC7U   /**< Borra el chip completo                          */
#define W25Q_CMD_ERASE_PROGRAM_SUSPEND      0x75U   /**< Suspende un borrado o programación en curso     */
#define W25Q_CMD_ERASE_PROGRAM_RESUME       0x7AU   /**< Reanuda el borrado o programación suspendido    */
#define W25Q_CMD_POWER_DOWN                 0xB9U   /**< Entra en modo de bajo consumo                   */
#define W25Q_CMD_RELEASE_POWER_DOWN         0xABU   /**< Sale del modo de bajo consumo                   */
#define W25Q_CMD_READ_MANUFACTURER          0x90U   /**< Lee fabricante + ID de dispositivo              */
#define W25Q_CMD_JEDEC_ID                   0x9FU   /**< Lee el JEDEC ID (fabricante + tipo + capacidad) */
#define W25Q_CMD_READ_UNIQUE_ID             0x4BU   /**< Lee el número de serie único de 64 bits         */
#define W25Q_CMD_READ_SFDP_REGISTER         0x5AU   /**< Lee la tabla SFDP (256 bytes)                   */
#define W25Q_CMD_ERASE_SECURITY_REGISTER    0x44U   /**< Borra un registro de seguridad                  */
#define W25Q_CMD_PROGRAM_SECURITY_REGISTER  0x42U   /**< Programa un registro de seguridad               */
#define W25Q_CMD_READ_SECURITY_REGISTER     0x48U   /**< Lee un registro de seguridad                    */
#define W25Q_CMD_GLOBAL_BLOCK_LOCK          0x7EU   /**< Bloquea todos los bloques/sectores              */
#define W25Q_CMD_GLOBAL_BLOCK_UNLOCK        0x98U   /**< Desbloquea todos los bloques/sectores           */
#define W25Q_CMD_INDIVIDUAL_BLOCK_LOCK      0x36U   /**< Bloquea un bloque/sector individual             */
#define W25Q_CMD_INDIVIDUAL_BLOCK_UNLOCK    0x39U   /**< Desbloquea un bloque/sector individual          */
#define W25Q_CMD_READ_BLOCK_LOCK            0x3DU   /**< Lee el estado de bloqueo de un bloque/sector    */
#define W25Q_CMD_ENABLE_RESET               0x66U   /**< Habilita el reset por software                  */
#define W25Q_CMD_RESET_DEVICE               0x99U   /**< Ejecuta el reset por software                   */
#define W25Q_CMD_ENTER_4BYTE_MODE           0xB7U   /**< Entra en direccionamiento de 4 bytes (>= W25Q256) */
#define W25Q_CMD_EXIT_4BYTE_MODE            0xE9U   /**< Sale al direccionamiento de 3 bytes             */
#define W25Q_CMD_WRITE_EXTENDED_ADDR_REG    0xC5U   /**< Escribe el registro de dirección extendida      */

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
    W25Q_INVALID_PARAM    = 4,    /**< Parámetro inválido (puntero NULL, dirección o longitud fuera de rango) */
    W25Q_UNSUPPORTED      = 5     /**< El chip detectado no soporta esta función (ej. modo de 4 bytes en < W25Q256) */
} W25Q_Status_t;

/**
 * @brief Modelos soportados de la familia W25Qxx.
 *
 *        El valor es el JEDEC ID sin el byte de fabricante repetido: el byte alto
 *        es el fabricante (0xEF = Winbond) y el bajo el tipo/capacidad devuelto por
 *        el comando 0x9F. W25Q_Init() lo detecta automáticamente.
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
 *        de 256 Mb en adelante admiten 4 bytes para direccionar toda la capacidad.
 */
typedef enum {
    W25Q_ADDRESS_MODE_3_BYTE = 0x00,  /**< Direcciones de 3 bytes (hasta 16 MB) */
    W25Q_ADDRESS_MODE_4_BYTE = 0x01   /**< Direcciones de 4 bytes (>= W25Q256)  */
} W25Q_AddressMode_t;

/**
 * @brief Registros de seguridad disponibles (256 bytes cada uno).
 *
 *        El valor coincide con el byte alto de la dirección que exige el chip en
 *        los comandos 0x44 / 0x42 / 0x48.
 */
typedef enum {
    W25Q_SECURITY_REGISTER_1 = 0x10,  /**< Registro de seguridad 1 */
    W25Q_SECURITY_REGISTER_2 = 0x20,  /**< Registro de seguridad 2 */
    W25Q_SECURITY_REGISTER_3 = 0x30   /**< Registro de seguridad 3 */
} W25Q_SecurityRegister_t;

/**
 * @brief Máscaras de bits del registro de estado 1.
 */
typedef enum {
    W25Q_STATUS1_SRP0                          = (1 << 7),  /**< Status Register Protect 0                     */
    W25Q_STATUS1_SEC_OR_TB                     = (1 << 6),  /**< Sector protect o Top/Bottom protect           */
    W25Q_STATUS1_TB_OR_BP3                     = (1 << 5),  /**< Top/Bottom protect o Block protect 3          */
    W25Q_STATUS1_BP2                           = (1 << 4),  /**< Block protect 2                               */
    W25Q_STATUS1_BP1                           = (1 << 3),  /**< Block protect 1                               */
    W25Q_STATUS1_BP0                           = (1 << 2),  /**< Block protect 0                               */
    W25Q_STATUS1_WRITE_ENABLE_LATCH            = (1 << 1),  /**< WEL: escritura habilitada                     */
    W25Q_STATUS1_BUSY                          = (1 << 0)   /**< BUSY: borrado/escritura en curso              */
} W25Q_Status1_t;

/**
 * @brief Máscaras de bits del registro de estado 2.
 */
typedef enum {
    W25Q_STATUS2_SUSPEND_STATUS                = (1 << 7),  /**< Operación suspendida                          */
    W25Q_STATUS2_COMPLEMENT_PROTECT            = (1 << 6),  /**< Complement protect                            */
    W25Q_STATUS2_SECURITY_REGISTER_3_LOCK      = (1 << 5),  /**< Bloqueo del registro de seguridad 3           */
    W25Q_STATUS2_SECURITY_REGISTER_2_LOCK      = (1 << 4),  /**< Bloqueo del registro de seguridad 2           */
    W25Q_STATUS2_SECURITY_REGISTER_1_LOCK      = (1 << 3),  /**< Bloqueo del registro de seguridad 1           */
    W25Q_STATUS2_QUAD_ENABLE                   = (1 << 1),  /**< Quad Enable (no usado en SPI estándar)        */
    W25Q_STATUS2_SRP1                          = (1 << 0)   /**< Status Register Protect 1                     */
} W25Q_Status2_t;

/**
 * @brief Máscaras de bits del registro de estado 3.
 */
typedef enum {
    W25Q_STATUS3_HOLD_RESET_FUNCTION           = (1 << 7),  /**< Función del pin /HOLD o /RESET                */
    W25Q_STATUS3_DRIVE_STRENGTH_100            = (0 << 5),  /**< Fuerza de salida del driver al 100%           */
    W25Q_STATUS3_DRIVE_STRENGTH_75             = (1 << 5),  /**< Fuerza de salida del driver al 75%            */
    W25Q_STATUS3_DRIVE_STRENGTH_50             = (2 << 5),  /**< Fuerza de salida del driver al 50%            */
    W25Q_STATUS3_DRIVE_STRENGTH_25             = (3 << 5),  /**< Fuerza de salida del driver al 25%            */
    W25Q_STATUS3_WRITE_PROTECT_SELECTION       = (1 << 2),  /**< Selección del esquema de protección           */
    W25Q_STATUS3_POWER_UP_ADDRESS_MODE         = (1 << 1),  /**< Modo de direccionamiento tras el arranque     */
    W25Q_STATUS3_CURRENT_ADDRESS_MODE          = (1 << 0)   /**< Modo de direccionamiento actual (1 = 4 bytes) */
} W25Q_Status3_t;

/**
 * @brief Información del chip detectado en W25Q_Init().
 */
typedef struct {
    W25Q_Type_t        type;             /**< Modelo detectado a partir del JEDEC ID          */
    uint8_t            manufacturer_id;  /**< ID de fabricante (0xEF para Winbond)            */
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

// ----------------------------------------------------------------------------
// Inicialización y configuración
// ----------------------------------------------------------------------------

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
 *         - W25Q_ERROR          si el chip no responde o el ID leído no es válido.
 *         - W25Q_TIMEOUT        si la memoria no queda lista dentro del timeout.
 *         - W25Q_INVALID_PARAM  si @p hspi o @p cs_port son NULL.
 */
W25Q_Status_t W25Q_Init(SPI_HandleTypeDef* hspi, GPIO_TypeDef* cs_port, uint16_t cs_pin);

/**
 * @brief Desinicializa el módulo W25Q, liberando recursos y marcando el módulo como no inicializado.
 *
 * @return W25Q_Status_t Siempre retorna W25Q_OK.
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
 * @brief Establece el modo de direccionamiento de la memoria.
 *
 * @param[in] mode Modo de direccionamiento deseado (3 o 4 bytes).
 * @return W25Q_Status_t
 *         - W25Q_OK               si el modo se aplicó correctamente.
 *         - W25Q_ERROR            si falló la comunicación con el chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 *         - W25Q_UNSUPPORTED      si se pide el modo de 4 bytes en un chip menor a W25Q256.
 */
W25Q_Status_t W25Q_SetAddressMode(W25Q_AddressMode_t mode);

/**
 * @brief Obtiene el modo de direccionamiento activo.
 *
 * @param[out] mode Puntero donde se guardará el modo actual.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la operación fue exitosa.
 *         - W25Q_INVALID_PARAM    si @p mode es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetAddressMode(W25Q_AddressMode_t* mode);

// ----------------------------------------------------------------------------
// Lectura y escritura de datos
// ----------------------------------------------------------------------------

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
 *         - W25Q_INVALID_PARAM    si @p data es NULL o el rango excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_Read(uint32_t addr, uint8_t* data, uint32_t len);

/**
 * @brief Lee datos con el comando de lectura rápida (0x0B, un byte dummy).
 *
 *        Permite frecuencias de reloj SPI más altas que W25Q_Read().
 *
 * @param[in]  addr Dirección inicial de lectura.
 * @param[out] data Puntero al buffer destino.
 * @param[in]  len  Número de bytes a leer.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p data es NULL o el rango excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_FastRead(uint32_t addr, uint8_t* data, uint32_t len);

/**
 * @brief Escribe datos en cualquier dirección, gestionando el borrado automáticamente.
 *
 *        Para cada sector afectado hace el ciclo completo lectura-modificación-
 *        borrado-escritura, de modo que el llamante no tiene que alinear la
 *        dirección ni borrar previamente. Es cómodo pero lento y desgasta la
 *        memoria: si los datos van a un sector ya borrado, usar W25Q_PageProgram().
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
 * @brief Programa hasta una página (256 bytes) sin borrado previo.
 *
 *        La escritura no puede cruzar el límite de página: si @p addr + @p len
 *        sobrepasa el final de la página, el chip da la vuelta al inicio de la
 *        misma página y sobrescribe. La zona destino debe estar borrada (0xFF).
 *
 * @param[in] addr Dirección de programación.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir (1 … 256).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la programación fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si la programación excedió W25Q_PAGE_PROGRAM_TIMEOUT_MS.
 *         - W25Q_INVALID_PARAM    si @p data es NULL, @p len es 0 o mayor a 256,
 *                                 o la dirección excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_PageProgram(uint32_t addr, const uint8_t* data, uint16_t len);

// ----------------------------------------------------------------------------
// Borrado
// ----------------------------------------------------------------------------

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
 * @brief Borra el bloque de 32 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque a borrar.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el borrado fue exitoso.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si el borrado excedió W25Q_ERASE_32K_TIMEOUT_MS.
 *         - W25Q_INVALID_PARAM    si la dirección excede la capacidad del chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseBlock32K(uint32_t addr);

/**
 * @brief Borra el bloque de 64 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque a borrar.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el borrado fue exitoso.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si el borrado excedió W25Q_ERASE_64K_TIMEOUT_MS.
 *         - W25Q_INVALID_PARAM    si la dirección excede la capacidad del chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseBlock64K(uint32_t addr);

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

// ----------------------------------------------------------------------------
// Control de escritura y registros de estado
// ----------------------------------------------------------------------------

/**
 * @brief Habilita la escritura poniendo a 1 el latch WEL.
 *
 * @note  Las funciones de escritura y borrado de esta librería ya lo hacen
 *        internamente; solo hace falta llamarla para secuencias manuales.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_WriteEnable(void);

/**
 * @brief Habilita la escritura volátil de los registros de estado (comando 0x50).
 *
 *        Los cambios hechos tras este comando no se graban de forma permanente:
 *        se pierden al quitar la alimentación.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_VolatileSRWriteEnable(void);

/**
 * @brief Deshabilita la escritura limpiando el latch WEL.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_WriteDisable(void);

/**
 * @brief Lee el registro de estado 1.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status1_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p status es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetStatus1(uint8_t* status);

/**
 * @brief Lee el registro de estado 2.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status2_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p status es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetStatus2(uint8_t* status);

/**
 * @brief Lee el registro de estado 3.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status3_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p status es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetStatus3(uint8_t* status);

/**
 * @brief Escribe el registro de estado 1.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status1_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la escritura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si excedió W25Q_WRITE_STATUS_TIMEOUT_MS.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_SetStatus1(uint8_t status);

/**
 * @brief Escribe el registro de estado 2.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status2_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la escritura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si excedió W25Q_WRITE_STATUS_TIMEOUT_MS.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_SetStatus2(uint8_t status);

/**
 * @brief Escribe el registro de estado 3.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status3_t).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la escritura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si excedió W25Q_WRITE_STATUS_TIMEOUT_MS.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_SetStatus3(uint8_t status);

/**
 * @brief Indica si la memoria está ocupada con un borrado o programación.
 *
 * @param[out] busy Puntero donde se guardará true si el bit BUSY está activo.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la consulta fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p busy es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_IsBusy(bool* busy);

/**
 * @brief Espera de forma bloqueante a que la memoria termine la operación en curso.
 *
 * @param[in] timeout_ms Tiempo máximo de espera [ms].
 * @return W25Q_Status_t
 *         - W25Q_OK               si la memoria quedó lista antes del timeout.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si la memoria siguió ocupada al vencer @p timeout_ms.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_WaitReady(uint32_t timeout_ms);

/**
 * @brief Suspende el borrado o la programación en curso.
 *
 *        Permite leer otras zonas de la memoria mientras la operación queda en pausa.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseProgramSuspend(void);

/**
 * @brief Reanuda el borrado o la programación suspendidos.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseProgramResume(void);

// ----------------------------------------------------------------------------
// Energía y reset
// ----------------------------------------------------------------------------

/**
 * @brief Pone la memoria en modo de bajo consumo (Power-Down).
 *
 *        En este estado solo se acepta el comando de salida; el resto se ignora.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_PowerDown(void);

/**
 * @brief Saca la memoria del modo de bajo consumo.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_ReleasePowerDown(void);

/**
 * @brief Reinicia el chip por software (secuencia 0x66 + 0x99).
 *
 * @note  No debe ejecutarse con una operación de borrado o programación en curso,
 *        porque los datos afectados quedarían corruptos.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el reset se ejecutó correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_Reset(void);

// ----------------------------------------------------------------------------
// Identificación
// ----------------------------------------------------------------------------

/**
 * @brief Lee el ID de fabricante y el ID de dispositivo (comando 0x90).
 *
 * @param[out] manufacturer Puntero donde se guardará el ID de fabricante (0xEF).
 * @param[out] device_id    Puntero donde se guardará el ID de dispositivo.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si algún puntero es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetManufacturerDeviceID(uint8_t* manufacturer, uint8_t* device_id);

/**
 * @brief Lee el JEDEC ID (comando 0x9F).
 *
 * @param[out] manufacturer Puntero donde se guardará el ID de fabricante (0xEF).
 * @param[out] device_id    Buffer de 2 bytes: [0] tipo de memoria, [1] capacidad.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si algún puntero es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetJedecID(uint8_t* manufacturer, uint8_t device_id[2]);

/**
 * @brief Lee el número de serie único de 64 bits del chip.
 *
 * @param[out] id Buffer de 8 bytes donde se guardará el identificador único.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p id es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetUniqueID(uint8_t id[8]);

/**
 * @brief Lee la tabla SFDP (Serial Flash Discoverable Parameters).
 *
 * @param[out] sfdp Buffer de 256 bytes donde se guardará la tabla.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p sfdp es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GetSFDP(uint8_t sfdp[256]);

// ----------------------------------------------------------------------------
// Registros de seguridad
// ----------------------------------------------------------------------------

/**
 * @brief Borra un registro de seguridad completo (256 bytes a 0xFF).
 *
 * @param[in] num Registro de seguridad a borrar.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el borrado fue exitoso.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si excedió W25Q_ERASE_SECURITY_TIMEOUT_MS.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_EraseSecurityRegister(W25Q_SecurityRegister_t num);

/**
 * @brief Programa los 256 bytes de un registro de seguridad.
 *
 * @param[in] num  Registro de seguridad a programar.
 * @param[in] data Buffer de 256 bytes con los datos a escribir.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la programación fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_TIMEOUT          si excedió W25Q_PROGRAM_SECURITY_TIMEOUT_MS.
 *         - W25Q_INVALID_PARAM    si @p data es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_ProgramSecurityRegister(W25Q_SecurityRegister_t num, const uint8_t data[256]);

/**
 * @brief Lee los 256 bytes de un registro de seguridad.
 *
 * @param[in]  num  Registro de seguridad a leer.
 * @param[out] data Buffer de 256 bytes donde se guardará el contenido.
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p data es NULL.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_ReadSecurityRegister(W25Q_SecurityRegister_t num, uint8_t data[256]);

// ----------------------------------------------------------------------------
// Bloqueo de bloques y sectores
// ----------------------------------------------------------------------------

/**
 * @brief Bloquea todos los bloques y sectores de la memoria.
 *
 * @note  Requiere que el esquema de protección individual esté seleccionado
 *        (bit WPS del registro de estado 3).
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GlobalBlockLock(void);

/**
 * @brief Desbloquea todos los bloques y sectores de la memoria.
 *
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_GlobalBlockUnlock(void);

/**
 * @brief Bloquea el bloque o sector que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque o sector a bloquear.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si la dirección excede la capacidad del chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_IndividualBlockLock(uint32_t addr);

/**
 * @brief Desbloquea el bloque o sector que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque o sector a desbloquear.
 * @return W25Q_Status_t
 *         - W25Q_OK               si el comando se envió correctamente.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si la dirección excede la capacidad del chip.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_IndividualBlockUnlock(uint32_t addr);

/**
 * @brief Lee el estado de bloqueo del bloque o sector indicado.
 *
 * @param[in]  addr  Dirección dentro del bloque o sector a consultar.
 * @param[out] value Puntero donde se guardará el estado leído (bit 0 a 1 = bloqueado).
 * @return W25Q_Status_t
 *         - W25Q_OK               si la lectura fue exitosa.
 *         - W25Q_ERROR            si falló la comunicación SPI.
 *         - W25Q_INVALID_PARAM    si @p value es NULL o la dirección excede la capacidad.
 *         - W25Q_NOT_INITIALIZED  si el módulo no fue inicializado.
 */
W25Q_Status_t W25Q_ReadBlockLock(uint32_t addr, uint8_t* value);

#ifdef __cplusplus
}
#endif

#endif /* W25Q_H */
