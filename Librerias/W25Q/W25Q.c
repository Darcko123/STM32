/**
 * @file W25Q.c
 * @brief Librería para memorias Flash SPI NOR Winbond W25Qxx en STM32.
 *
 * @details Implementa la capa de transporte SPI (control de /CS y troceado de
 *          transferencias largas), la detección automática del chip por JEDEC ID,
 *          el direccionamiento de 3 y 4 bytes y las operaciones básicas de
 *          lectura, escritura y borrado de la familia W25Qxx.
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

#include "W25Q.h"

#include <string.h>

// ============================================================================
// CONSTANTES PRIVADAS
// ============================================================================

/* -- Comandos W25Qxx usados por el driver -- */
#define W25Q_CMD_POWER_DOWN         0xB9U   /**< Entra en Deep Power-Down                        */
#define W25Q_CMD_RELEASE_POWER_DOWN 0xABU   /**< Sale de Deep Power-Down                         */
#define W25Q_CMD_WRITE_ENABLE       0x06U   /**< Habilita escritura (pone el latch WEL a 1)      */
#define W25Q_CMD_READ_STATUS_REG1   0x05U   /**< Lee el registro de estado 1                     */
#define W25Q_CMD_READ_STATUS_REG3   0x15U   /**< Lee el registro de estado 3                     */
#define W25Q_CMD_READ_DATA          0x03U   /**< Lectura normal (sin ciclos dummy)               */
#define W25Q_CMD_PAGE_PROGRAM       0x02U   /**< Programa hasta 256 bytes en una página          */
#define W25Q_CMD_SECTOR_ERASE_4K    0x20U   /**< Borra un sector de 4 KB                         */
#define W25Q_CMD_CHIP_ERASE         0xC7U   /**< Borra el chip completo                          */
#define W25Q_CMD_JEDEC_ID           0x9FU   /**< Lee el JEDEC ID (fabricante + tipo + capacidad) */
#define W25Q_CMD_ENABLE_RESET       0x66U   /**< Habilita el reset por software                  */
#define W25Q_CMD_RESET_DEVICE       0x99U   /**< Ejecuta el reset por software                   */
#define W25Q_CMD_ENTER_4BYTE_MODE   0xB7U   /**< Entra en direccionamiento de 4 bytes (>= W25Q256) */

#define W25Q_STATUS1_BUSY           0x01U   /**< Bit BUSY del registro de estado 1 */
#define W25Q_STATUS3_ADS            0x01U   /**< Bit ADS del registro de estado 3 (1 = direcciones de 4 bytes) */

/**
 * @brief Plazo de la espera previa a cada comando [ms].
 *
 *        Cubre el borrado de sector, la operación de escritura más larga que
 *        el driver puede dejar a medias tras un TIMEOUT.
 */
#define W25Q_PRE_COMMAND_TIMEOUT_MS W25Q_ERASE_4K_TIMEOUT_MS

/**
 * @brief Tamaño máximo de cada troceo de una transferencia SPI [bytes].
 *
 *        HAL_SPI_Receive() limita el tamaño a 16 bits, mientras que una lectura
 *        puede abarcar toda la memoria. Se trocea en bloques de este tamaño,
 *        todos dentro de la misma activación de /CS.
 */
#define W25Q_SPI_CHUNK_SIZE         1024U

/**
 * @brief Longitud máxima de la trama de comando: 1 byte de instrucción y
 *        hasta 4 bytes de dirección.
 */
#define W25Q_FRAME_MAX_LEN          5U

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
 *        borrado-escritura. Cuesta 4 KB de RAM permanentes.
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
static uint8_t                  w25q_BuildFrame(uint8_t cmd, uint32_t addr, uint8_t* frame);
static W25Q_Status_t            w25q_WaitReady(uint32_t timeout_ms);
static W25Q_Status_t            w25q_WriteEnable(void);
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
 * @brief Arma la trama de un comando direccionado según el modo de direccionamiento activo.
 *
 * @param[in]  cmd   Instrucción a enviar.
 * @param[in]  addr  Dirección de la operación.
 * @param[out] frame Buffer de al menos W25Q_FRAME_MAX_LEN bytes.
 * @return Longitud útil de @p frame: 4 o 5 bytes.
 */
static uint8_t w25q_BuildFrame(uint8_t cmd, uint32_t addr, uint8_t* frame)
{
    uint8_t len = 0U;

    frame[len++] = cmd;

    if (W25Q_Chip.address_mode == W25Q_ADDRESS_MODE_4_BYTE) {
        frame[len++] = (uint8_t)(addr >> 24);
    }

    frame[len++] = (uint8_t)(addr >> 16);
    frame[len++] = (uint8_t)(addr >> 8);
    frame[len++] = (uint8_t)(addr);

    return len;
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
    uint8_t  cmd   = W25Q_CMD_READ_STATUS_REG1;

    for (;;) {
        uint8_t       status1 = 0U;
        W25Q_Status_t status  = w25q_Transfer(&cmd, 1U, NULL, 0U, &status1, 1U);

        if (status != W25Q_OK) { return status; }

        if ((status1 & W25Q_STATUS1_BUSY) == 0U) { return W25Q_OK; }

        if ((HAL_GetTick() - start) > timeout_ms) { return W25Q_TIMEOUT; }
    }
}

/**
 * @brief Espera a que la memoria quede libre y pone el latch WEL a 1.
 *
 * @note  Si una operación anterior venció su plazo, el chip puede seguir BUSY.
 *        En ese estado ignora WREN y el comando siguiente, y la espera posterior
 *        devolvería OK sin haber escrito nada; esperar antes lo evita.
 *
 * @return W25Q_Status_t
 */
static W25Q_Status_t w25q_WriteEnable(void)
{
    W25Q_Status_t status = w25q_WaitReady(W25Q_PRE_COMMAND_TIMEOUT_MS);
    if (status != W25Q_OK) { return status; }

    return w25q_Command(W25Q_CMD_WRITE_ENABLE);
}

/**
 * @brief Programa hasta una página, sin validar parámetros ni inicialización.
 *
 *        Uso interno: los llamantes ya han comprobado el rango.
 */
static W25Q_Status_t w25q_PageProgram(uint32_t addr, const uint8_t* data, uint16_t len)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len = w25q_BuildFrame(W25Q_CMD_PAGE_PROGRAM, addr, frame);
    W25Q_Status_t status;

    status = w25q_WriteEnable();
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

    /* Re-Init: limpiar estado anterior. Se ignora a propósito: solo puede
       devolver NOT_INITIALIZED, y aquí sabemos que sí lo está. */
    if (W25Q_Initialized) {
        (void)W25Q_DeInit();
    }

    W25Q_hspi        = hspi;
    W25Q_CS_Port     = cs_port;
    W25Q_CS_Pin      = cs_pin;

    /* Estado de partida: 3 bytes de dirección y modelo desconocido. */
    memset(&W25Q_Chip, 0, sizeof(W25Q_Chip));
    W25Q_Chip.address_mode = W25Q_ADDRESS_MODE_3_BYTE;

    w25q_CsHigh();

    /* En Deep Power-Down la memoria ignora todo salvo 0xAB, y un reset del MCU
       no la despierta (solo un corte de alimentación). */
    status = w25q_Command(W25Q_CMD_RELEASE_POWER_DOWN);
    if (status != W25Q_OK) { return status; }

    /* tRES1: 3 µs en W25Q; 1 ms cubre también compatibles (PUYA, GigaDevice...). */
    HAL_Delay(1U);

    /* Reset por software (0x66 + 0x99): deja la memoria en un estado conocido
       aunque el MCU se haya reiniciado en mitad de una operación. */
    status = w25q_Command(W25Q_CMD_ENABLE_RESET);
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_RESET_DEVICE);
    if (status != W25Q_OK) { return status; }

    /* Margen amplio para el tiempo de reset interno (tRST). */
    HAL_Delay(10U);

    /* Identificación del chip por JEDEC ID (0x9F). Se hace antes de sondear
       BUSY: si el chip no responde, MISO se lee como 0xFF y BUSY parecería
       activo para siempre, dando un TIMEOUT engañoso en vez de un ERROR. */
    status = w25q_Transfer(&cmd, 1U, NULL, 0U, jedec, 3U);
    if (status != W25Q_OK) { return status; }

    entry = w25q_LookupChip(jedec[2]);
    /* 0x00/0xFF = bus muerto. Se acepta cualquier fabricante (0xEF Winbond,
       0x85 PUYA...) cuyo código de capacidad siga la tabla de Winbond. */
    if ((jedec[0] == 0x00U) || (jedec[0] == 0xFFU) || (entry == NULL)) { return W25Q_ERROR; }

    status = w25q_WaitReady(W25Q_RESET_TIMEOUT_MS);
    if (status != W25Q_OK) { return status; }

    W25Q_Chip.type            = entry->type;
    W25Q_Chip.manufacturer_id = jedec[0];
    W25Q_Chip.memory_type     = jedec[1];
    W25Q_Chip.capacity_code   = jedec[2];
    W25Q_Chip.capacity_bytes  = entry->capacity_bytes;
    W25Q_Chip.sector_count    = entry->capacity_bytes / W25Q_SECTOR_SIZE;
    W25Q_Chip.page_count      = entry->capacity_bytes / W25Q_PAGE_SIZE;

    /* Por encima de 16 MB las direcciones de 3 bytes se quedan cortas, así que
       los modelos de 256 Mb o más pasan a modo de 4 bytes. */
    if (W25Q_Chip.type >= W25Q_TYPE_W25Q256) {
        uint8_t status3 = 0U;

        status = w25q_Command(W25Q_CMD_ENTER_4BYTE_MODE);
        if (status != W25Q_OK) { return status; }

        /* Si el chip no aceptó 0xB7 seguiría interpretando 3 bytes de dirección
           y cada acceso caería en otra posición sin dar error. Se confirma con
           el bit ADS del registro de estado 3. */
        cmd    = W25Q_CMD_READ_STATUS_REG3;
        status = w25q_Transfer(&cmd, 1U, NULL, 0U, &status3, 1U);
        if (status != W25Q_OK)                  { return status;     }
        if ((status3 & W25Q_STATUS3_ADS) == 0U) { return W25Q_ERROR; }

        W25Q_Chip.address_mode = W25Q_ADDRESS_MODE_4_BYTE;
    }

    W25Q_Initialized = 1U;

    return W25Q_OK;
}

/**
 * @brief Desinicializa el driver W25Q liberando la configuración almacenada.
 *
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_DeInit(void)
{
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }

    /* Best-effort: dejar la memoria en Deep Power-Down. Si falla, se
       desinicializa igual. */
    (void)w25q_Command(W25Q_CMD_POWER_DOWN);

    memset(&W25Q_Chip, 0, sizeof(W25Q_Chip));
    W25Q_hspi        = NULL;
    W25Q_CS_Port     = NULL;
    W25Q_CS_Pin      = 0U;
    W25Q_Initialized = 0U;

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
    uint8_t       frame_len;
    W25Q_Status_t status;

    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }
    if (len == 0U)              { return W25Q_OK;              }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    /* Con BUSY activo el chip ignora 0x03 y se leería basura con status OK. */
    status = w25q_WaitReady(W25Q_PRE_COMMAND_TIMEOUT_MS);
    if (status != W25Q_OK) { return status; }

    frame_len = w25q_BuildFrame(W25Q_CMD_READ_DATA, addr, frame);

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
 * @brief Programa datos sin leer ni borrar el sector previamente.
 *
 * @param[in] addr Dirección inicial de escritura.
 * @param[in] data Puntero a los datos a escribir.
 * @param[in] len  Número de bytes a escribir.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_WriteNoErase(uint32_t addr, const uint8_t* data, uint32_t len)
{
    if (data == NULL)           { return W25Q_INVALID_PARAM;   }
    if (W25Q_Initialized != 1U) { return W25Q_NOT_INITIALIZED; }
    if (len == 0U)              { return W25Q_OK;              }

    if (!w25q_RangeValid(addr, len)) { return W25Q_INVALID_PARAM; }

    return w25q_WriteNoCheck(addr, data, len);
}

/**
 * @brief Borra el sector de 4 KB que contiene la dirección indicada.
 *
 * @param[in] addr Dirección dentro del sector a borrar.
 * @return W25Q_Status_t
 */
W25Q_Status_t W25Q_EraseSector4K(uint32_t addr)
{
    uint8_t       frame[W25Q_FRAME_MAX_LEN];
    uint8_t       frame_len;
    W25Q_Status_t status;

    if (W25Q_Initialized != 1U)     { return W25Q_NOT_INITIALIZED; }
    if (!w25q_RangeValid(addr, 1U)) { return W25Q_INVALID_PARAM;   }

    frame_len = w25q_BuildFrame(W25Q_CMD_SECTOR_ERASE_4K, addr, frame);

    status = w25q_WriteEnable();
    if (status != W25Q_OK) { return status; }

    status = w25q_Transfer(frame, frame_len, NULL, 0U, NULL, 0U);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_ERASE_4K_TIMEOUT_MS);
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

    status = w25q_WriteEnable();
    if (status != W25Q_OK) { return status; }

    status = w25q_Command(W25Q_CMD_CHIP_ERASE);
    if (status != W25Q_OK) { return status; }

    return w25q_WaitReady(W25Q_ERASE_CHIP_TIMEOUT_MS);
}
