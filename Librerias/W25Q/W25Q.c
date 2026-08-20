/**
 * @file W25Q.c
 * @brief Librería para memorias Flash SPI NOR Winbond W25Qxx en STM32.
 *
 * @details Implementa la capa de transporte SPI (control de /CS y troceado de
 *          transferencias largas), la detección automática del chip por JEDEC ID,
 *          el direccionamiento de 3 y 4 bytes, las operaciones de lectura,
 *          programación y borrado, los registros de estado y de seguridad, el
 *          bloqueo de bloques y el control de energía de la familia W25Qxx.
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

#include "W25Q.h"

#include <string.h>

// ============================================================================
// CONSTANTES PRIVADAS
// ============================================================================

#define W25Q_MANUFACTURER_WINBOND   0xEFU   /**< Byte de fabricante Winbond en el JEDEC ID */

/**
 * @brief Tamaño máximo de cada troceo de una transferencia SPI [bytes].
 *
 *        HAL_SPI_Receive() limita el tamaño a 16 bits, mientras que una lectura
 *        puede abarcar toda la memoria. Se trocea en bloques de este tamaño,
 *        todos dentro de la misma activación de /CS.
 */
#define W25Q_SPI_CHUNK_SIZE         1024U

/**
 * @brief Longitud máxima de la trama de comando: 1 byte de instrucción,
 *        hasta 4 bytes de dirección y 1 byte dummy.
 */
#define W25Q_FRAME_MAX_LEN          6U

// ============================================================================
// TIPOS PRIVADOS
// ============================================================================

/**
 * @brief Entrada de la tabla de modelos soportados.
 *
 *        El byte de capacidad del JEDEC ID (comando 0x9F) no sigue una regla
 *        aritmética uniforme en toda la familia (salta de 0x19 a 0x20 entre el
 *        W25Q256 y el W25Q512), por lo que la correspondencia se resuelve con
 *        una tabla explícita en lugar de con una fórmula.
 */
typedef struct {
    W25Q_Type_t type;             /**< Modelo correspondiente                        */
    uint8_t     capacity_code;    /**< Tercer byte del JEDEC ID (código de capacidad) */
    uint32_t    capacity_bytes;   /**< Capacidad total [bytes]                       */
} W25Q_ChipEntry_t;

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static SPI_HandleTypeDef*   W25Q_hspi           = NULL; /**< Handle de SPI utilizado para comunicarse con la memoria Flash */
static GPIO_TypeDef*        W25Q_CS_Port        = NULL; /**< Puerto GPIO del pin /CS (Chip Select) */
static uint16_t             W25Q_CS_Pin         = 0U;   /**< Pin GPIO del pin /CS (Chip Select) */
static uint8_t              W25Q_Initialized    = 0U;   /**< Bandera para verificar si el módulo está inicializado */

static W25Q_Info_t          W25Q_Chip;                  /**< Información del chip detectado en W25Q_Init() */

/**
 * @brief Buffer de trabajo de un sector completo.
 *
 *        Lo usa únicamente W25Q_Write() para el ciclo lectura-modificación-
 *        borrado-escritura. Cuesta 4 KB de RAM permanentes: en un MCU con poca
 *        memoria conviene usar W25Q_PageProgram() sobre sectores ya borrados y
 *        prescindir de W25Q_Write().
 */
static uint8_t              W25Q_SectorBuffer[W25Q_SECTOR_SIZE];

/**
 * @brief Modelos soportados con su código de capacidad JEDEC y su tamaño.
 */
static const W25Q_ChipEntry_t W25Q_ChipTable[] = {
    { W25Q_TYPE_W25Q10,  0x11U,   128UL * 1024UL },  /* W25Q10,    1 Mb  */
    { W25Q_TYPE_W25Q20,  0x12U,   256UL * 1024UL },  /* W25Q20,    2 Mb  */
    { W25Q_TYPE_W25Q40,  0x13U,   512UL * 1024UL },  /* W25Q40,    4 Mb  */
    { W25Q_TYPE_W25Q80,  0x14U,     1UL * 1024UL * 1024UL },  /* W25Q80,    8 Mb  */
    { W25Q_TYPE_W25Q16,  0x15U,     2UL * 1024UL * 1024UL },  /* W25Q16,   16 Mb  */
    { W25Q_TYPE_W25Q32,  0x16U,     4UL * 1024UL * 1024UL },  /* W25Q32,   32 Mb  */
    { W25Q_TYPE_W25Q64,  0x17U,     8UL * 1024UL * 1024UL },  /* W25Q64,   64 Mb  */
    { W25Q_TYPE_W25Q128, 0x18U,    16UL * 1024UL * 1024UL },  /* W25Q128, 128 Mb  */
    { W25Q_TYPE_W25Q256, 0x19U,    32UL * 1024UL * 1024UL },  /* W25Q256, 256 Mb  */
    { W25Q_TYPE_W25Q512, 0x20U,    64UL * 1024UL * 1024UL },  /* W25Q512, 512 Mb  */
    { W25Q_TYPE_W25Q01,  0x21U,   128UL * 1024UL * 1024UL },  /* W25Q01,    1 Gb  */
    { W25Q_TYPE_W25Q02,  0x22U,   256UL * 1024UL * 1024UL }   /* W25Q02,    2 Gb  */
};

#define W25Q_CHIP_TABLE_LEN (sizeof(W25Q_ChipTable) / sizeof(W25Q_ChipTable[0]))

// ============================================================================
// PROTOTIPOS DE FUNCIONES PRIVADAS
// ============================================================================

static void                     w25q_CsLow(void);
static void                     w25q_CsHigh(void);
static W25Q_Status_t            w25q_Transfer(const uint8_t* tx, uint16_t tx_len,
                                              const uint8_t* payload, uint16_t payload_len,
                                              uint8_t* rx, uint32_t rx_len);
static W25Q_Status_t            w25q_Command(uint8_t cmd);
static uint8_t                  w25q_PutAddress(uint8_t* buf, uint32_t addr);
static W25Q_Status_t            w25q_SetExtendedAddress(uint32_t addr);
static W25Q_Status_t            w25q_BuildFrame(uint8_t cmd, uint32_t addr, uint8_t* frame, uint8_t* frame_len);
static W25Q_Status_t            w25q_ReadStatus(uint8_t cmd, uint8_t* status);
static W25Q_Status_t            w25q_WriteStatus(uint8_t cmd, uint8_t value);
static W25Q_Status_t            w25q_WaitReady(uint32_t timeout_ms);
static W25Q_Status_t            w25q_Reset(void);
static W25Q_Status_t            w25q_EraseCommand(uint8_t cmd, uint32_t addr, uint32_t timeout_ms);
static W25Q_Status_t            w25q_LockCommand(uint8_t cmd, uint32_t addr);
static W25Q_Status_t            w25q_PageProgram(uint32_t addr, const uint8_t* data, uint16_t len);
static W25Q_Status_t            w25q_WriteNoCheck(uint32_t addr, const uint8_t* data, uint32_t len);
static bool                     w25q_RangeValid(uint32_t addr, uint32_t len);
static const W25Q_ChipEntry_t*  w25q_LookupChip(uint8_t capacity_code);

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

/**
 * @brief Activa el chip select (/CS a nivel bajo) para iniciar una transacción.
 */
static void w25q_CsLow(void)
{
    HAL_GPIO_WritePin(W25Q_CS_Port, W25Q_CS_Pin, GPIO_PIN_RESET);
}

/**
 * @brief Desactiva el chip select (/CS a nivel alto) para cerrar la transacción.
 *
 * @note  Es el flanco de subida de /CS el que hace que la Flash ejecute el
 *        comando recibido, así que toda trama debe terminar aquí.
 */
static void w25q_CsHigh(void)
{
    HAL_GPIO_WritePin(W25Q_CS_Port, W25Q_CS_Pin, GPIO_PIN_SET);
}

/**
 * @brief Ejecuta una transacción SPI completa con /CS activo de principio a fin.
 *
 *        Envía primero la trama de comando, después (opcionalmente) una carga de
 *        datos, y por último lee la respuesta. Los tres tramos comparten la misma
 *        activación de /CS, tal como exige el protocolo de la W25Qxx.
 *
 * @param[in]  tx          Trama de comando y dirección (puede ser NULL).
 * @param[in]  tx_len      Longitud de la trama de comando.
 * @param[in]  payload     Datos a escribir tras la trama (puede ser NULL).
 * @param[in]  payload_len Longitud de los datos a escribir.
 * @param[out] rx          Buffer de recepción (puede ser NULL).
 * @param[in]  rx_len      Número de bytes a leer.
 * @return W25Q_Status_t
 */
static W25Q_Status_t w25q_Transfer(const uint8_t* tx, uint16_t tx_len,
                                   const uint8_t* payload, uint16_t payload_len,
                                   uint8_t* rx, uint32_t rx_len)
{
    HAL_StatusTypeDef hal = HAL_OK;

    w25q_CsLow();

    if ((tx != NULL) && (tx_len > 0U)) {
        hal = HAL_SPI_Transmit(W25Q_hspi, (uint8_t*)tx, tx_len, W25Q_TIMEOUT_MS);
    }

    if ((hal == HAL_OK) && (payload != NULL) && (payload_len > 0U)) {
        hal = HAL_SPI_Transmit(W25Q_hspi, (uint8_t*)payload, payload_len,
                               (uint32_t)W25Q_TIMEOUT_MS + payload_len);
    }

    /* La lectura se trocea porque HAL_SPI_Receive() limita el tamaño a 16 bits.
       Mientras /CS siga abajo la Flash sigue entregando bytes consecutivos, así
       que los trozos forman una única lectura continua. */
    while ((hal == HAL_OK) && (rx != NULL) && (rx_len > 0U)) {
        uint16_t chunk = (rx_len > W25Q_SPI_CHUNK_SIZE) ? (uint16_t)W25Q_SPI_CHUNK_SIZE : (uint16_t)rx_len;

        hal = HAL_SPI_Receive(W25Q_hspi, rx, chunk, (uint32_t)W25Q_TIMEOUT_MS + chunk);

        rx     += chunk;
        rx_len -= chunk;
    }

    w25q_CsHigh();

    if (hal == HAL_TIMEOUT) { return W25Q_TIMEOUT; }
    if (hal != HAL_OK)      { return W25Q_ERROR;   }

    return W25Q_OK;
}

/**
 * @brief Envía un comando de un solo byte, sin dirección ni datos.
 */
static W25Q_Status_t w25q_Command(uint8_t cmd)
{
    return w25q_Transfer(&cmd, 1U, NULL, 0U, NULL, 0U);
}

/**
 * @brief Escribe la dirección en @p buf según el modo de direccionamiento activo.
 *
 * @param[out] buf  Destino de los bytes de dirección.
 * @param[in]  addr Dirección a serializar.
 * @return Número de bytes escritos: 3 o 4.
 */
static uint8_t w25q_PutAddress(uint8_t* buf, uint32_t addr)
{
    uint8_t len = 0U;

    if (W25Q_Chip.address_mode == W25Q_ADDRESS_MODE_4_BYTE) {
        buf[len++] = (uint8_t)(addr >> 24);
    }

    buf[len++] = (uint8_t)(addr >> 16);
    buf[len++] = (uint8_t)(addr >> 8);
    buf[len++] = (uint8_t)(addr);

    return len;
}

/**
 * @brief Carga los bits 31-24 de la dirección en el registro de dirección extendida.
 *
 *        Es la vía para alcanzar por encima de 16 MB sin salir del modo de 3
 *        bytes. El comando 0xC5 exige el latch WEL, que además consume.
 */
static W25Q_Status_t w25q_SetExtendedAddress(uint32_t addr)
{
    uint8_t frame[2];

    W25Q_Status_t status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    frame[0] = W25Q_CMD_WRITE_EXTENDED_ADDR_REG;
    frame[1] = (uint8_t)(addr >> 24);

    return w25q_Transfer(frame, 2U, NULL, 0U, NULL, 0U);
}

/**
 * @brief Arma la trama de un comando direccionado y prepara el chip para recibirla.
 *
 *        Si el chip supera los 16 MB y está en modo de 3 bytes, antes carga los
 *        bits altos de la dirección en el registro de dirección extendida.
 *
 * @param[in]  cmd       Instrucción a enviar.
 * @param[in]  addr      Dirección de la operación.
 * @param[out] frame     Buffer de al menos W25Q_FRAME_MAX_LEN bytes.
 * @param[out] frame_len Longitud útil de @p frame.
 * @return W25Q_Status_t
 */
static W25Q_Status_t w25q_BuildFrame(uint8_t cmd, uint32_t addr, uint8_t* frame, uint8_t* frame_len)
{
    if ((W25Q_Chip.address_mode == W25Q_ADDRESS_MODE_3_BYTE) &&
        (W25Q_Chip.type >= W25Q_TYPE_W25Q256)) {
        W25Q_Status_t status = w25q_SetExtendedAddress(addr);
        if (status != W25Q_OK) { return status; }
    }

    frame[0]   = cmd;
    *frame_len = (uint8_t)(1U + w25q_PutAddress(&frame[1], addr));

    return W25Q_OK;
}

/**
 * @brief Lee un registro de estado con el comando indicado.
 */
static W25Q_Status_t w25q_ReadStatus(uint8_t cmd, uint8_t* status)
{
    return w25q_Transfer(&cmd, 1U, NULL, 0U, status, 1U);
}

/**
 * @brief Escribe un registro de estado y espera a que la memoria termine.
 *
 * @note  Usa la habilitación volátil (0x50) igual que el driver de referencia:
 *        el cambio no se graba de forma permanente y no consume ciclos de
 *        escritura del registro, que son limitados.
 */
static W25Q_Status_t w25q_WriteStatus(uint8_t cmd, uint8_t value)
{
    uint8_t frame[2];

    W25Q_Status_t status = w25q_Command(W25Q_CMD_VOLATILE_SR_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    frame[0] = cmd;
    frame[1] = value;

    status = w25q_Transfer(frame, 2U, NULL, 0U, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_WRITE_STATUS_TIMEOUT_MS);
}

/**
 * @brief Sondea el bit BUSY hasta que la memoria queda lista o vence el plazo.
 *
 * @note  El sondeo es continuo, sin espera entre lecturas: las operaciones más
 *        cortas (programar una página) vencen en pocos milisegundos y una espera
 *        de 1 ms dejaría margen para muy pocos intentos.
 *
 * @param[in] timeout_ms Plazo máximo [ms].
 * @return W25Q_Status_t
 */
static W25Q_Status_t w25q_WaitReady(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    for (;;) {
        uint8_t       status1 = 0U;
        W25Q_Status_t status  = w25q_ReadStatus(W25Q_CMD_READ_STATUS_REG1, &status1);

        if (status != W25Q_OK) { return status; }

        if ((status1 & (uint8_t)W25Q_STATUS1_BUSY) == 0U) { return W25Q_OK; }

        if ((HAL_GetTick() - start) > timeout_ms) { return W25Q_TIMEOUT; }
    }
}

/**
 * @brief Ejecuta la secuencia de reset por software, sin comprobar la inicialización.
 *
 *        Uso interno: W25Q_Init() la necesita antes de dar el módulo por
 *        inicializado.
 */
static W25Q_Status_t w25q_Reset(void)
{
    W25Q_Status_t status = w25q_Command(W25Q_CMD_ENABLE_RESET);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_RESET_DEVICE);
    if (status != W25Q_OK) { return status; }

    /* Margen amplio para el tiempo de reset interno (tRST). */
    HAL_Delay(10U);

    return W25Q_OK;
}

/**
 * @brief Ejecuta un comando de borrado direccionado y espera a que termine.
 *
 * @param[in] cmd        Instrucción de borrado (sector, bloque de 32 K o de 64 K).
 * @param[in] addr       Dirección dentro de la zona a borrar.
 * @param[in] timeout_ms Plazo máximo de la operación [ms].
 * @return W25Q_Status_t
 */
static W25Q_Status_t w25q_EraseCommand(uint8_t cmd, uint32_t addr, uint32_t timeout_ms)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    /* El registro de dirección extendida, si hace falta, se carga antes del
       Write Enable: el comando 0xC5 consume el latch WEL al ejecutarse. */
    status = w25q_BuildFrame(cmd, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    status = w25q_Transfer(frame, frame_len, NULL, 0U, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(timeout_ms);
}

/**
 * @brief Ejecuta un comando de bloqueo o desbloqueo individual de bloque/sector.
 *
 * @note  El driver de referencia no envía el Write Enable previo, pero el
 *        datasheet lo exige para estas instrucciones: sin el latch WEL activo
 *        la memoria las ignora en silencio.
 */
static W25Q_Status_t w25q_LockCommand(uint8_t cmd, uint32_t addr)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    status = w25q_BuildFrame(cmd, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    return w25q_Transfer(frame, frame_len, NULL, 0U, NULL, 0U);
}

/**
 * @brief Programa hasta una página, sin validar parámetros ni inicialización.
 *
 *        Uso interno: los llamantes ya han comprobado el rango.
 */
static W25Q_Status_t w25q_PageProgram(uint32_t addr, const uint8_t* data, uint16_t len)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    status = w25q_BuildFrame(W25Q_CMD_PAGE_PROGRAM, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    status = w25q_Transfer(frame, frame_len, data, len, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_PAGE_PROGRAM_TIMEOUT_MS);
}

/**
 * @brief Escribe una longitud arbitraria troceándola en páginas, sin borrado previo.
 *
 *        El primer trozo llega solo hasta el final de la página que contiene
 *        @p addr; a partir de ahí van páginas completas. La zona destino debe
 *        estar borrada.
 */
static W25Q_Status_t w25q_WriteNoCheck(uint32_t addr, const uint8_t* data, uint32_t len)
{
    while (len > 0U) {
        uint32_t page_remain = W25Q_PAGE_SIZE - (addr % W25Q_PAGE_SIZE);

        if (page_remain > len) { page_remain = len; }

        W25Q_Status_t status = w25q_PageProgram(addr, data, (uint16_t)page_remain);
        if (status != W25Q_OK) { return status; }

        addr += page_remain;
        data += page_remain;
        len  -= page_remain;
    }

    return W25Q_OK;
}

/**
 * @brief Comprueba que el rango [addr, addr + len) cabe en la memoria detectada.
 *
 * @return true si el rango es válido, false en caso contrario.
 */
static bool w25q_RangeValid(uint32_t addr, uint32_t len)
{
    if (len == 0U)                        { return false; }
    if (addr >= W25Q_Chip.capacity_bytes) { return false; }

    /* Se compara así, y no como 'addr + len', para no desbordar el uint32_t. */
    return (len <= (W25Q_Chip.capacity_bytes - addr));
}

/**
 * @brief Busca en la tabla de modelos el que corresponde a un código de capacidad.
 *
 * @param[in] capacity_code Tercer byte del JEDEC ID.
 * @return Puntero a la entrada de la tabla, o NULL si el modelo no está soportado.
 */
static const W25Q_ChipEntry_t* w25q_LookupChip(uint8_t capacity_code)
{
    for (uint32_t i = 0U; i < W25Q_CHIP_TABLE_LEN; i++) {
        if (W25Q_ChipTable[i].capacity_code == capacity_code) {
            return &W25Q_ChipTable[i];
        }
    }

    return NULL;
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

// ----------------------------------------------------------------------------
// Inicialización y configuración
// ----------------------------------------------------------------------------

/**
 * @brief Inicializa el driver W25Q y detecta el chip conectado.
 *
 * @param[in] hspi     Puntero al handle de SPI usado para hablar con la memoria.
 * @param[in] cs_port  Puerto GPIO del pin /CS (Chip Select).
 * @param[in] cs_pin   Número de pin GPIO para /CS.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_Init(SPI_HandleTypeDef* hspi, GPIO_TypeDef* cs_port, uint16_t cs_pin)
{
    uint8_t                 jedec[3] = {0U};
    uint8_t                 cmd      = W25Q_CMD_JEDEC_ID;
    const W25Q_ChipEntry_t* entry;
    W25Q_Status_t           status;

    if ((hspi == NULL) || (cs_port == NULL)) { return W25Q_INVALID_PARAM; }

    W25Q_hspi    = hspi;
    W25Q_CS_Port = cs_port;
    W25Q_CS_Pin  = cs_pin;

    /* Estado de partida: 3 bytes de dirección y modelo desconocido. Así las
       funciones privadas arman las tramas de sondeo sin tocar el registro de
       dirección extendida, que todavía no se sabe si el chip soporta. */
    memset(&W25Q_Chip, 0, sizeof(W25Q_Chip));
    W25Q_Chip.address_mode = W25Q_ADDRESS_MODE_3_BYTE;

    w25q_CsHigh();

    /* Reset por software: deja la memoria en un estado conocido aunque el MCU
       se haya reiniciado en mitad de una operación. */
    status = w25q_Reset();
    if (status != W25Q_OK) {
        (void)W25Q_DeInit();
        return status;
    }

    status = w25q_WaitReady(W25Q_WRITE_STATUS_TIMEOUT_MS);
    if (status != W25Q_OK) {
        (void)W25Q_DeInit();
        return status;
    }

    /* Identificación del chip por JEDEC ID (0x9F). */
    status = w25q_Transfer(&cmd, 1U, NULL, 0U, jedec, 3U);
    if (status != W25Q_OK) {
        (void)W25Q_DeInit();
        return status;
    }

    entry = w25q_LookupChip(jedec[2]);
    if ((jedec[0] != W25Q_MANUFACTURER_WINBOND) || (entry == NULL)) {
        (void)W25Q_DeInit();
        return W25Q_ERROR;
    }

    W25Q_Chip.type            = entry->type;
    W25Q_Chip.manufacturer_id = jedec[0];
    W25Q_Chip.memory_type     = jedec[1];
    W25Q_Chip.capacity_code   = jedec[2];
    W25Q_Chip.capacity_bytes  = entry->capacity_bytes;
    W25Q_Chip.sector_count    = entry->capacity_bytes / W25Q_SECTOR_SIZE;
    W25Q_Chip.page_count      = entry->capacity_bytes / W25Q_PAGE_SIZE;

    W25Q_Initialized = 1U;

    /* Por encima de 16 MB las direcciones de 3 bytes se quedan cortas, así que
       los modelos de 256 Mb o más arrancan en modo de 4 bytes. */
    if (W25Q_Chip.type >= W25Q_TYPE_W25Q256) {
        status = W25Q_SetAddressMode(W25Q_ADDRESS_MODE_4_BYTE);
        if (status != W25Q_OK) {
            (void)W25Q_DeInit();
            return status;
        }
    }

    return W25Q_OK;
}

/**
 * @brief Desinicializa el módulo W25Q, liberando recursos y marcando el módulo como no inicializado.
 *
 * @return W25Q_Status_t Siempre retorna W25Q_OK.
 */
W25Q_Status_t W25Q_DeInit(void)
{
    W25Q_hspi        = NULL;
    W25Q_CS_Port     = NULL;
    W25Q_CS_Pin      = 0U;
    W25Q_Initialized = 0U;

    memset(&W25Q_Chip, 0, sizeof(W25Q_Chip));

    return W25Q_OK;
}

/**
 * @brief Obtiene la información del chip detectado durante la inicialización.
 *
 * @param[out] info Puntero a la estructura donde se guardarán los datos del chip.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetInfo(W25Q_Info_t* info)
{
    if (info == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    *info = W25Q_Chip;

    return W25Q_OK;
}

/**
 * @brief Establece el modo de direccionamiento de la memoria.
 *
 * @param[in] mode Modo de direccionamiento deseado (3 o 4 bytes).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_SetAddressMode(W25Q_AddressMode_t mode)
{
    uint8_t       cmd;
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    if ((mode == W25Q_ADDRESS_MODE_4_BYTE) && (W25Q_Chip.type < W25Q_TYPE_W25Q256)) {
        return W25Q_UNSUPPORTED;
    }

    cmd = (mode == W25Q_ADDRESS_MODE_4_BYTE) ? W25Q_CMD_ENTER_4BYTE_MODE : W25Q_CMD_EXIT_4BYTE_MODE;

    status = w25q_Command(cmd);
    if (status != W25Q_OK) { return status; }

    W25Q_Chip.address_mode = mode;

    return W25Q_OK;
}

/**
 * @brief Obtiene el modo de direccionamiento activo.
 *
 * @param[out] mode Puntero donde se guardará el modo actual.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetAddressMode(W25Q_AddressMode_t* mode)
{
    if (mode == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    *mode = W25Q_Chip.address_mode;

    return W25Q_OK;
}

// ----------------------------------------------------------------------------
// Lectura y escritura de datos
// ----------------------------------------------------------------------------

/**
 * @brief Lee datos de la memoria con el comando de lectura normal (0x03).
 *
 * @param[in]  addr Dirección inicial de lectura.
 * @param[out] data Puntero al buffer destino.
 * @param[in]  len  Número de bytes a leer.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_Read(uint32_t addr, uint8_t* data, uint32_t len)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }
    if (len == 0U)              { return W25Q_OK;              }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    status = w25q_BuildFrame(W25Q_CMD_READ_DATA, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    return w25q_Transfer(frame, frame_len, NULL, 0U, data, len);
}

/**
 * @brief Lee datos con el comando de lectura rápida (0x0B, un byte dummy).
 *
 * @param[in]  addr Dirección inicial de lectura.
 * @param[out] data Puntero al buffer destino.
 * @param[in]  len  Número de bytes a leer.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_FastRead(uint32_t addr, uint8_t* data, uint32_t len)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }
    if (len == 0U)              { return W25Q_OK;              }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    status = w25q_BuildFrame(W25Q_CMD_FAST_READ, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    /* Byte dummy: le da al chip el tiempo extra que necesita para servir los
       datos a la frecuencia de reloj más alta que admite esta lectura. */
    frame[frame_len] = 0x00U;
    frame_len++;

    return w25q_Transfer(frame, frame_len, NULL, 0U, data, len);
}

/**
 * @brief Escribe datos en cualquier dirección, gestionando el borrado automáticamente.
 *
 * @param[in] addr Dirección inicial de escritura.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_Write(uint32_t addr, const uint8_t* data, uint32_t len)
{
    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }
    if (len == 0U)              { return W25Q_OK;              }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    while (len > 0U) {
        uint32_t      sector_base = addr - (addr % W25Q_SECTOR_SIZE);
        uint32_t      offset      = addr - sector_base;
        uint32_t      chunk       = W25Q_SECTOR_SIZE - offset;
        uint32_t      i;
        bool          erased      = true;
        W25Q_Status_t status;

        if (chunk > len) { chunk = len; }

        status = W25Q_Read(sector_base, W25Q_SectorBuffer, W25Q_SECTOR_SIZE);
        if (status != W25Q_OK) { return status; }

        /* Programar solo puede pasar bits de 1 a 0. Si el tramo destino ya está
           borrado no hace falta el ciclo de borrado: se escribe directamente y
           se ahorra desgaste del sector. */
        for (i = 0U; i < chunk; i++) {
            if (W25Q_SectorBuffer[offset + i] != 0xFFU) {
                erased = false;
                break;
            }
        }

        if (erased) {
            status = w25q_WriteNoCheck(addr, data, chunk);
        } else {
            /* Hay datos que conservar: se modifica la copia en RAM del sector
               completo, se borra el sector y se reescribe entero. */
            memcpy(&W25Q_SectorBuffer[offset], data, chunk);

            status = W25Q_EraseSector4K(sector_base);
            if (status == W25Q_OK) {
                status = w25q_WriteNoCheck(sector_base, W25Q_SectorBuffer, W25Q_SECTOR_SIZE);
            }
        }

        if (status != W25Q_OK) { return status; }

        addr += chunk;
        data += chunk;
        len  -= chunk;
    }

    return W25Q_OK;
}

/**
 * @brief Programa hasta una página (256 bytes) sin borrado previo.
 *
 * @param[in] addr Dirección de programación.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir (1 … 256).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_PageProgram(uint32_t addr, const uint8_t* data, uint16_t len)
{
    if (data == NULL)                          { return W25Q_INVALID_PARAM;   }
    if ((len == 0U) || (len > W25Q_PAGE_SIZE)) { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U)                { return W25Q_NOT_INITIALIZED; }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    return w25q_PageProgram(addr, data, len);
}

// ----------------------------------------------------------------------------
// Borrado
// ----------------------------------------------------------------------------

/**
 * @brief Borra el sector de 4 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del sector a borrar.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseSector4K(uint32_t addr)
{
    if (W25Q_Initialized != 1U)   { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM; }

    return w25q_EraseCommand(W25Q_CMD_SECTOR_ERASE_4K, addr, W25Q_ERASE_4K_TIMEOUT_MS);
}

/**
 * @brief Borra el bloque de 32 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque a borrar.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseBlock32K(uint32_t addr)
{
    if (W25Q_Initialized != 1U)   { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM; }

    return w25q_EraseCommand(W25Q_CMD_BLOCK_ERASE_32K, addr, W25Q_ERASE_32K_TIMEOUT_MS);
}

/**
 * @brief Borra el bloque de 64 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque a borrar.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseBlock64K(uint32_t addr)
{
    if (W25Q_Initialized != 1U)   { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM; }

    return w25q_EraseCommand(W25Q_CMD_BLOCK_ERASE_64K, addr, W25Q_ERASE_64K_TIMEOUT_MS);
}

/**
 * @brief Borra el chip completo.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseChip(void)
{
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_CHIP_ERASE);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_ERASE_CHIP_TIMEOUT_MS);
}

// ----------------------------------------------------------------------------
// Control de escritura y registros de estado
// ----------------------------------------------------------------------------

/**
 * @brief Habilita la escritura poniendo a 1 el latch WEL.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_WriteEnable(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_WRITE_ENABLE);
}

/**
 * @brief Habilita la escritura volátil de los registros de estado (comando 0x50).
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_VolatileSRWriteEnable(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_VOLATILE_SR_WRITE_ENABLE);
}

/**
 * @brief Deshabilita la escritura limpiando el latch WEL.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_WriteDisable(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_WRITE_DISABLE);
}

/**
 * @brief Lee el registro de estado 1.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status1_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetStatus1(uint8_t* status)
{
    if (status == NULL)         { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_ReadStatus(W25Q_CMD_READ_STATUS_REG1, status);
}

/**
 * @brief Lee el registro de estado 2.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status2_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetStatus2(uint8_t* status)
{
    if (status == NULL)         { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_ReadStatus(W25Q_CMD_READ_STATUS_REG2, status);
}

/**
 * @brief Lee el registro de estado 3.
 *
 * @param[out] status Puntero donde se guardará el valor leído (ver W25Q_Status3_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetStatus3(uint8_t* status)
{
    if (status == NULL)         { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_ReadStatus(W25Q_CMD_READ_STATUS_REG3, status);
}

/**
 * @brief Escribe el registro de estado 1.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status1_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_SetStatus1(uint8_t status)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_WriteStatus(W25Q_CMD_WRITE_STATUS_REG1, status);
}

/**
 * @brief Escribe el registro de estado 2.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status2_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_SetStatus2(uint8_t status)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_WriteStatus(W25Q_CMD_WRITE_STATUS_REG2, status);
}

/**
 * @brief Escribe el registro de estado 3.
 *
 * @param[in] status Valor a escribir (ver W25Q_Status3_t).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_SetStatus3(uint8_t status)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_WriteStatus(W25Q_CMD_WRITE_STATUS_REG3, status);
}

/**
 * @brief Indica si la memoria está ocupada con un borrado o una programación.
 *
 * @param[out] busy Puntero donde se guardará el estado (true = ocupada).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_IsBusy(bool* busy)
{
    uint8_t       status1 = 0U;
    W25Q_Status_t status;

    if (busy == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_ReadStatus(W25Q_CMD_READ_STATUS_REG1, &status1);
    if (status != W25Q_OK) { return status; }

    *busy = ((status1 & (uint8_t)W25Q_STATUS1_BUSY) != 0U);

    return W25Q_OK;
}

/**
 * @brief Espera a que la memoria termine la operación en curso.
 *
 * @param[in] timeout_ms Plazo máximo de espera [ms].
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_WaitReady(uint32_t timeout_ms)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_WaitReady(timeout_ms);
}

/**
 * @brief Suspende el borrado o la programación en curso.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseProgramSuspend(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_ERASE_PROGRAM_SUSPEND);
}

/**
 * @brief Reanuda el borrado o la programación suspendido.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseProgramResume(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_ERASE_PROGRAM_RESUME);
}

// ----------------------------------------------------------------------------
// Control de energía y reset
// ----------------------------------------------------------------------------

/**
 * @brief Entra en modo de bajo consumo.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_PowerDown(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Command(W25Q_CMD_POWER_DOWN);
}

/**
 * @brief Sale del modo de bajo consumo.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_ReleasePowerDown(void)
{
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_RELEASE_POWER_DOWN);
    if (status != W25Q_OK) { return status; }

    /* El chip necesita unos microsegundos (tRES1) antes de aceptar el siguiente
       comando; 1 ms de la HAL es el retardo más corto disponible y sobra. */
    HAL_Delay(1U);

    return W25Q_OK;
}

/**
 * @brief Ejecuta un reset por software de la memoria.
 *
 * @note  Es una secuencia de dos comandos: primero se habilita el reset (0x66)
 *        y después se ejecuta (0x99). No se puede llamar mientras haya una
 *        operación en curso.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_Reset(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    return w25q_Reset();
}

// ----------------------------------------------------------------------------
// Identificación
// ----------------------------------------------------------------------------

/**
 * @brief Lee el identificador de fabricante y de dispositivo (comando 0x90).
 *
 * @param[out] manufacturer Puntero donde se guardará el ID de fabricante.
 * @param[out] device_id    Puntero donde se guardará el ID de dispositivo.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetManufacturerDeviceID(uint8_t* manufacturer, uint8_t* device_id)
{
    uint8_t       frame[4];
    uint8_t       out[2] = {0U};
    W25Q_Status_t status;

    if ((manufacturer == NULL) || (device_id == NULL)) { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U)                        { return W25Q_NOT_INITIALIZED; }

    /* El comando espera una dirección de 3 bytes que debe valer 0 para que la
       memoria devuelva primero el fabricante y después el dispositivo. */
    frame[0] = W25Q_CMD_READ_MANUFACTURER;
    frame[1] = 0x00U;
    frame[2] = 0x00U;
    frame[3] = 0x00U;

    status = w25q_Transfer(frame, 4U, NULL, 0U, out, 2U);
    if (status != W25Q_OK) { return status; }

    *manufacturer = out[0];
    *device_id    = out[1];

    return W25Q_OK;
}

/**
 * @brief Lee el JEDEC ID (comando 0x9F).
 *
 * @param[out] manufacturer Puntero donde se guardará el ID de fabricante.
 * @param[out] device_id    Buffer de 2 bytes: [0] tipo de memoria, [1] capacidad.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetJedecID(uint8_t* manufacturer, uint8_t device_id[2])
{
    uint8_t       jedec[3] = {0U};
    uint8_t       cmd      = W25Q_CMD_JEDEC_ID;
    W25Q_Status_t status;

    if ((manufacturer == NULL) || (device_id == NULL)) { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U)                        { return W25Q_NOT_INITIALIZED; }

    status = w25q_Transfer(&cmd, 1U, NULL, 0U, jedec, 3U);
    if (status != W25Q_OK) { return status; }

    *manufacturer = jedec[0];
    device_id[0]  = jedec[1];
    device_id[1]  = jedec[2];

    return W25Q_OK;
}

/**
 * @brief Lee el número de serie único de 64 bits.
 *
 * @param[out] id Buffer de 8 bytes donde se guardará el identificador único.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetUniqueID(uint8_t id[8])
{
    uint8_t frame[W25Q_FRAME_MAX_LEN];
    uint8_t frame_len;

    if (id == NULL)             { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    /* Tras el comando van tantos bytes dummy como bytes tenga una dirección en
       el modo activo, más uno. */
    frame[0]  = W25Q_CMD_READ_UNIQUE_ID;
    frame_len = (W25Q_Chip.address_mode == W25Q_ADDRESS_MODE_4_BYTE) ? 6U : 5U;

    memset(&frame[1], 0x00, (size_t)frame_len - 1U);

    return w25q_Transfer(frame, frame_len, NULL, 0U, id, 8U);
}

/**
 * @brief Lee la tabla SFDP de 256 bytes.
 *
 * @param[out] sfdp Buffer de 256 bytes donde se guardará la tabla.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GetSFDP(uint8_t sfdp[256])
{
    uint8_t frame[5];

    if (sfdp == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    /* La tabla SFDP siempre se direcciona con 3 bytes más uno dummy, sea cual
       sea el modo de direccionamiento activo. */
    frame[0] = W25Q_CMD_READ_SFDP_REGISTER;
    frame[1] = 0x00U;
    frame[2] = 0x00U;
    frame[3] = 0x00U;
    frame[4] = 0x00U;

    return w25q_Transfer(frame, 5U, NULL, 0U, sfdp, 256U);
}

// ----------------------------------------------------------------------------
// Registros de seguridad
// ----------------------------------------------------------------------------

/**
 * @brief Borra un registro de seguridad completo (256 bytes a 0xFF).
 *
 * @param[in] num Registro de seguridad a borrar.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseSecurityRegister(W25Q_SecurityRegister_t num)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len;
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    /* La dirección de un registro de seguridad no es una dirección de memoria:
       el número de registro va en los bits 15-8 y el resto es 0. Por eso se arma
       a mano y no con w25q_BuildFrame(), que además tocaría el registro de
       dirección extendida sin necesidad. */
    frame[0]  = W25Q_CMD_ERASE_SECURITY_REGISTER;
    frame_len = (uint8_t)(1U + w25q_PutAddress(&frame[1], (uint32_t)num << 8));

    status = w25q_Transfer(frame, frame_len, NULL, 0U, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_ERASE_SECURITY_TIMEOUT_MS);
}

/**
 * @brief Programa los 256 bytes de un registro de seguridad.
 *
 * @param[in] num  Registro de seguridad a programar.
 * @param[in] data Buffer de 256 bytes con los datos a escribir.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_ProgramSecurityRegister(W25Q_SecurityRegister_t num, const uint8_t data[256])
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len;
    W25Q_Status_t status;

    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    frame[0]  = W25Q_CMD_PROGRAM_SECURITY_REGISTER;
    frame_len = (uint8_t)(1U + w25q_PutAddress(&frame[1], (uint32_t)num << 8));

    status = w25q_Transfer(frame, frame_len, data, 256U, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_PROGRAM_SECURITY_TIMEOUT_MS);
}

/**
 * @brief Lee los 256 bytes de un registro de seguridad.
 *
 * @param[in]  num  Registro de seguridad a leer.
 * @param[out] data Buffer de 256 bytes donde se guardará el contenido.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_ReadSecurityRegister(W25Q_SecurityRegister_t num, uint8_t data[256])
{
    uint8_t frame[W25Q_FRAME_MAX_LEN];
    uint8_t frame_len;

    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    frame[0]  = W25Q_CMD_READ_SECURITY_REGISTER;
    frame_len = (uint8_t)(1U + w25q_PutAddress(&frame[1], (uint32_t)num << 8));

    /* Byte dummy antes de que empiecen a salir los datos. */
    frame[frame_len] = 0x00U;
    frame_len++;

    return w25q_Transfer(frame, frame_len, NULL, 0U, data, 256U);
}

// ----------------------------------------------------------------------------
// Bloqueo de bloques y sectores
// ----------------------------------------------------------------------------

/**
 * @brief Bloquea todos los bloques y sectores de la memoria.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GlobalBlockLock(void)
{
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    return w25q_Command(W25Q_CMD_GLOBAL_BLOCK_LOCK);
}

/**
 * @brief Desbloquea todos los bloques y sectores de la memoria.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_GlobalBlockUnlock(void)
{
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    status = w25q_Command(W25Q_CMD_WRITE_ENABLE);
    if (status != W25Q_OK) { return status; }

    return w25q_Command(W25Q_CMD_GLOBAL_BLOCK_UNLOCK);
}

/**
 * @brief Bloquea el bloque o sector que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque o sector a bloquear.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_IndividualBlockLock(uint32_t addr)
{
    if (W25Q_Initialized != 1U)     { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM;   }

    return w25q_LockCommand(W25Q_CMD_INDIVIDUAL_BLOCK_LOCK, addr);
}

/**
 * @brief Desbloquea el bloque o sector que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del bloque o sector a desbloquear.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_IndividualBlockUnlock(uint32_t addr)
{
    if (W25Q_Initialized != 1U)     { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM;   }

    return w25q_LockCommand(W25Q_CMD_INDIVIDUAL_BLOCK_UNLOCK, addr);
}

/**
 * @brief Lee el estado de bloqueo del bloque o sector indicado.
 *
 * @param[in]  addr  Dirección dentro del bloque o sector a consultar.
 * @param[out] value Puntero donde se guardará el estado leído (bit 0 a 1 = bloqueado).
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_ReadBlockLock(uint32_t addr, uint8_t* value)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = 0U;
    W25Q_Status_t status;

    if (value == NULL)              { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U)     { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM;   }

    status = w25q_BuildFrame(W25Q_CMD_READ_BLOCK_LOCK, addr, frame, &frame_len);
    if (status != W25Q_OK) { return status; }

    return w25q_Transfer(frame, frame_len, NULL, 0U, value, 1U);
}
