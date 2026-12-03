/**
 * @file SX1262.h
 * @brief Librería para la gestión de un módulo LoRa SX1262 (Semtech) en STM32.
 *
 * @details Proporciona inicialización sobre SPI, transmisión y recepción LoRa en
 *          modos bloqueante y no bloqueante (IRQ/EXTI en DIO1), configuración de
 *          red y modulación, presets Meshtastic y telemetría (RSSI/SNR).
 *
 * @author Daniel Ruiz
 * @date Diciembre 03, 2026
 * @version 2.2.0
 */

#ifndef SX1262_H
#define SX1262_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

// ============================================================================
// MACROS Y CONSTANTES DE COMANDOS SX1262
// ============================================================================
#define SX126X_CMD_SET_SLEEP                  0x84
#define SX126X_CMD_SET_STANDBY                0x80
#define SX126X_CMD_SET_PACKET_TYPE            0x8A
#define SX126X_CMD_SET_RF_FREQUENCY           0x86
#define SX126X_CMD_SET_MODULATION_PARAMS      0x8B
#define SX126X_CMD_SET_PACKET_PARAMS          0x8C
#define SX126X_CMD_SET_TX_PARAMS              0x8E
#define SX126X_CMD_SET_PA_CONFIG              0x95
#define SX126X_CMD_SET_BUFFER_BASE_ADDRESS    0x8F
#define SX126X_CMD_SET_DIO_IRQ_PARAMS         0x08
#define SX126X_CMD_SET_TX                     0x83
#define SX126X_CMD_SET_RX                     0x82
#define SX126X_CMD_CLEAR_IRQ_STATUS           0x02
#define SX126X_CMD_GET_IRQ_STATUS             0x12
#define SX126X_CMD_GET_PACKET_STATUS          0x14
#define SX126X_CMD_GET_RSSI_INST              0x15
#define SX126X_CMD_WRITE_REGISTER             0x0D
#define SX126X_CMD_READ_REGISTER              0x1D
#define SX126X_CMD_WRITE_BUFFER               0x0E
#define SX126X_CMD_READ_BUFFER                0x1E
#define SX126X_CMD_GET_RX_BUFFER_STATUS       0x13
#define SX126X_CMD_SET_DIO2_AS_RF_SWITCH_CTRL 0x9D
#define SX126X_CMD_SET_REGULATOR_MODE         0x96
#define SX126X_CMD_SET_CAD_PARAMS             0x88
#define SX126X_CMD_SET_CAD                    0xC5

// Valores comunes
#define SX126X_PACKET_TYPE_GFSK      0x00
#define SX126X_PACKET_TYPE_LORA      0x01
#define SX126X_STANDBY_RC            0x00

// Dirección base del registro de Sync Word en modo GFSK (8 bytes: 0x06C0-0x06C7)
#define SX126X_REG_SYNC_WORD_BASE    0x06C0

// Registros de whitening y CRC en modo GFSK
#define SX126X_REG_WHITENING_SEED_MSB 0x06B8 /**< Bit 0 = MSB de la semilla; bits 7:1 reservados */
#define SX126X_REG_CRC_SEED_BASE      0x06BC /**< Semilla CRC (0x06BC-0x06BD) seguida del polinomio (0x06BE-0x06BF) */

// Semilla PN9 de whitening estándar (Semtech LoRaMac-node, RadioLib)
#define SX126X_FSK_WHITENING_SEED    0x01FF

// Modos de reposo (Sleep)
#define SX126X_SLEEP_START_WARM               0x04  /**< Mantiene la configuración en retención */
#define SX126X_SLEEP_START_COLD               0x00  /**< Pierde la configuración al despertar */
#define SX126X_SLEEP_RTC_WAKEUP               0x01  /**< Permite despertar mediante el temporizador RTC */

// IRQ Flags
#define SX126X_IRQ_TX_DONE                    (1 << 0)
#define SX126X_IRQ_RX_DONE                    (1 << 1)
#define SX126X_IRQ_PREAMBLE_DETECTED          (1 << 2)
#define SX126X_IRQ_SYNC_WORD_VALID            (1 << 3)
#define SX126X_IRQ_HEADER_VALID               (1 << 4)
#define SX126X_IRQ_HEADER_ERR                 (1 << 5)
#define SX126X_IRQ_CRC_ERR                    (1 << 6)
#define SX126X_IRQ_CAD_DONE                   (1 << 7)
#define SX126X_IRQ_CAD_DETECTED               (1 << 8)
#define SX126X_IRQ_TIMEOUT                    (1 << 9)

#define MESHTASTIC_US_CH0_FREQ   906875000UL

// Timeout
#define SX1262_MAX_BUSY_TIMEOUT 500     /**< milisegundos*/

// ============================================================================
// CONFIGURACIÓN LORA (ESTRUCTURAS)
// ============================================================================

/**
 * @brief Enumeración para valores de ancho de banda (BW) en modulación LoRa.
 */
typedef enum {
    BW_7_8_KHZ    = 0x00,
    BW_10_4_KHZ   = 0x08,
    BW_15_6_KHZ   = 0x01,
    BW_20_8_KHZ   = 0x09,
    BW_31_25_KHZ  = 0x02,
    BW_41_7_KHZ   = 0x0A,
    BW_62_5_KHZ   = 0x03,
    BW_125_KHZ    = 0x04,
    BW_250_KHZ    = 0x05,
    BW_500_KHZ    = 0x06
} lora_signal_bandwidth_t;

// ============================================================================
// MODO DE RED LORA (SYNC WORD)
// ============================================================================
/**
 * @brief Selecciona el modo de red LoRa, que determina el Sync Word enviado al chip.
 *
 * | Modo                   | Registro 0x0740 | Registro 0x0741 | Sync Word lógico |
 * |------------------------|-----------------|-----------------|------------------|
 * | LORA_NETWORK_PRIVATE   |      0x14       |      0x24       |      0x12        |
 * | LORA_NETWORK_PUBLIC    |      0x34       |      0x44       |      0x34        |
 * | LORA_NETWORK_MESHTASTIC|      0x24       |      0xB4       |      0x2B        |
 *
 * Nota: los valores de registro se calculan con la fórmula de Semtech:
 *   reg[0x0740] = (SW & 0xF0) | 0x04
 *   reg[0x0741] = ((SW & 0x0F) << 4) | 0x04
 * Para SW=0x2B: reg[0x0740]=(0x2B&0xF0)|0x04=0x24, reg[0x0741]=(0x0B<<4)|0x04=0xB4.
 *
 * Meshtastic usa el sync word 0x2B (definido en su firmware como LORA_PREAMBLE_LENGTH
 * con sync 0x2B). Permite interoperar directamente con nodos Meshtastic sin
 * modificar ningún otro parámetro de modulación.
 *
 * Si se necesita un sync word completamente personalizado, usar el campo
 * `lora_sync_word` de lora_config_t (distinto de 0 tiene prioridad sobre network_mode).
 */
typedef enum {
    LORA_NETWORK_PRIVATE    = 0,  /**< Sync Word 0x12 — red privada (por defecto LoRa) */
    LORA_NETWORK_PUBLIC     = 1,  /**< Sync Word 0x34 — red pública (LoRaWAN)          */
    LORA_NETWORK_MESHTASTIC = 2,  /**< Sync Word 0x2B — compatible con Meshtastic       */
} lora_network_mode_t;

/**
 * @brief Enumeración para valores de coding rate (CR) en modulación LoRa.
 */
typedef enum {
    CR_4_5 = 0x01,
    CR_4_6 = 0x02,
    CR_4_7 = 0x03,
    CR_4_8 = 0x04
} lora_coding_rate_t;

/**
 * @brief Enumeración para valores de shaping en modulación FSK. El valor BT determina la forma de la señal transmitida.
 */
typedef enum {
    LORA_FSK_SHAPING_NONE   = 0x00,
    LORA_FSK_SHAPING_BT_0_3 = 0x08,
    LORA_FSK_SHAPING_BT_0_5 = 0x09,
    LORA_FSK_SHAPING_BT_0_7 = 0x0A,
    LORA_FSK_SHAPING_BT_1_0 = 0x0B
} fsk_shaping_t;

/**
 * @brief Estructura para almacenar la configuración de modulación y red LoRa.
 *        El campo `config_pending` se establece en true si se han realizado cambios
 *        en la configuración que aún no se han aplicado al chip. Esto permite a las
 *        funciones de transmisión/recepción verificar si es necesario aplicar la configuración
 *        antes de operar.
 */
typedef struct {
    uint32_t frequency;                 // Hz (default: 915000000)
    uint8_t spreading_factor;           // 5 to 12 (default: 7)
    lora_signal_bandwidth_t bandwidth;  // BW_125_KHZ, BW_250_KHZ, BW_500_KHZ...
    lora_coding_rate_t coding_rate;     // CR_4_5, CR_4_6, CR_4_7, CR_4_8 (default: CR_4_5)
    int8_t tx_power;                    // -9 to 22 dBm (default: 20)
    uint16_t preamble_len;              // Default: 12
    bool iq_inverted;                   // IQ inversion (default: false/normal)
    lora_network_mode_t network_mode;   // Sync word: LORA_NETWORK_PRIVATE / PUBLIC / MESHTASTIC
    uint8_t lora_sync_word;             // Custom sync word (distinto de 0 tiene prioridad sobre network_mode)
    bool config_pending;                // true if changes not yet applied
} lora_config_t;

/**
 * @brief Enumeración para valores de ancho de banda de recepción (RX BW) en modulación GFSK.
 *        El chip solo admite este conjunto discreto de valores (ver datasheet SX1262 §13.4.9).
 */
typedef enum {
    FSK_RXBW_4_8_KHZ   = 0x1F,
    FSK_RXBW_5_8_KHZ   = 0x17,
    FSK_RXBW_7_3_KHZ   = 0x0F,
    FSK_RXBW_9_7_KHZ   = 0x1E,
    FSK_RXBW_11_7_KHZ  = 0x16,
    FSK_RXBW_14_6_KHZ  = 0x0E,
    FSK_RXBW_19_5_KHZ  = 0x1D,
    FSK_RXBW_23_4_KHZ  = 0x15,
    FSK_RXBW_29_3_KHZ  = 0x0D,
    FSK_RXBW_39_0_KHZ  = 0x1C,
    FSK_RXBW_46_9_KHZ  = 0x14,
    FSK_RXBW_58_6_KHZ  = 0x0C,
    FSK_RXBW_78_2_KHZ  = 0x1B,
    FSK_RXBW_93_8_KHZ  = 0x13,
    FSK_RXBW_117_3_KHZ = 0x0B,
    FSK_RXBW_156_2_KHZ = 0x1A,
    FSK_RXBW_187_2_KHZ = 0x12,
    FSK_RXBW_234_3_KHZ = 0x0A,
    FSK_RXBW_312_0_KHZ = 0x19,
    FSK_RXBW_373_6_KHZ = 0x11,
    FSK_RXBW_467_0_KHZ = 0x09
} fsk_rx_bandwidth_t;

/**
 * @brief Enumeración para el tipo de CRC en modulación GFSK.
 *
 *        Los tipos de 2 bytes se configuran con los pares estándar del
 *        datasheet (§6.2.3.5), así que interoperan con cualquier transceptor
 *        que use el mismo estándar:
 *        - FSK_CRC_2_BYTE     → CRC-16 IBM   (semilla 0xFFFF, polinomio 0x8005)
 *        - FSK_CRC_2_BYTE_INV → CRC-16 CCITT (semilla 0x1D0F, polinomio 0x1021, invertido)
 *        Los de 1 byte usan los valores de reset (0x1D0F / 0x1021).
 */
typedef enum {
    FSK_CRC_OFF        = 0x01,
    FSK_CRC_1_BYTE     = 0x00,
    FSK_CRC_2_BYTE     = 0x02, /**< CRC-16 IBM */
    FSK_CRC_1_BYTE_INV = 0x04,
    FSK_CRC_2_BYTE_INV = 0x06  /**< CRC-16 CCITT (default de Semtech y RadioLib) */
} fsk_crc_type_t;

/**
 * @brief Estructura para almacenar la configuración de modulación FSK/GFSK.
 *        El campo `config_pending` se establece en true si se han realizado cambios
 *        en la configuración que aún no se han aplicado al chip. Esto permite a las
 *        funciones de transmisión/recepción verificar si es necesario aplicar la configuración
 *        antes de operar.
 */
typedef struct {
    uint32_t frequency;                 // Hz (default: 915000000)
    uint32_t bitrate;                   // Bit rate in bps (default: 50000)
    float freq_dev;                     // Frequency deviation in kHz (default: 5.0)
    fsk_shaping_t shaping;              // Gaussian BT shaping (LORA_FSK_SHAPING_*)
    fsk_rx_bandwidth_t rx_bandwidth;    // FSK_RXBW_4_8_KHZ ... FSK_RXBW_467_0_KHZ (default: FSK_RXBW_156_2_KHZ)
    int8_t tx_power;                    // -9 to 22 dBm (default: 20)
    uint16_t preamble_len;              // Preamble length in bytes (default: 5)
    uint8_t fsk_sync_word[8];           // Sync word bytes (default: 0x12, 0xAD)
    uint8_t sync_word_len;              // Sync word length (default: 2)
    bool fixed_length;                  // Fixed vs variable length packets
    uint8_t payload_len;                // Payload length for fixed mode (ignorado en longitud variable: la RX acepta hasta 255 bytes)
    fsk_crc_type_t crc_type;            // FSK_CRC_OFF / 1_BYTE / 2_BYTE (IBM) / *_INV (2_BYTE_INV = CCITT) (default: FSK_CRC_2_BYTE_INV)
    bool whitening;                     // Enable whitening, semilla PN9 0x01FF (default: true)
    bool config_pending;                // true if changes not yet applied
} fsk_config_t;

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================
/**
 * @brief Enumeración para estados de retorno del SX1262.
 */
typedef enum {
    SX1262_OK              = 0,     /**< Operación exitosa */
    SX1262_ERROR           = 1,     /**< Error en la operación */
    SX1262_TIMEOUT         = 2,     /**< Timeout en la operación */
    SX1262_NOT_INITIALIZED = 3,     /**< Módulo no inicializado */
    SX1262_INVALID_PARAM   = 4,     /**< Parámetro inválido */
    SX1262_RX_BUSY         = 5,     /**< El módulo está en modo RX, esperando paquete (modo IT) */
    SX1262_TX_BUSY         = 6,     /**< El módulo está en modo TX, enviando paquete (modo IT) */
    SX1262_RX_NO_PACKET    = 7,     /**< DIO1 subió sin paquete completo: flanco espurio o
                                         falso sync detectado en el ruido. Evento benigno:
                                         el chip sigue en RX continuo, no hay que rearmar. */
    SX1262_RX_BUFFER_TOO_SMALL = 8  /**< El paquete recibido no cabe en el buffer del llamante.
                                         El buffer NO se modifica; *length devuelve el tamaño
                                         real del paquete para que el llamante pueda
                                         dimensionar su buffer o descartar el paquete. */
} SX1262_Status_t;

// ============================================================================
// ESTRUCTURAS PREDEFINIDAS PARA MESHTASTIC
// ============================================================================

/**
 * @brief Presets de modulación LoRa de Meshtastic para la región US (915 MHz).
 *        SF y BW según documentación oficial de Meshtastic.
 *        Definidas en SX1262.c para evitar la advertencia -Wunused-variable.
 */
extern const lora_config_t LongSlow;
extern const lora_config_t LongFast;
extern const lora_config_t MediumSlow;
extern const lora_config_t MediumFast;
extern const lora_config_t ShortSlow;
extern const lora_config_t ShortFast;

// ============================================================================
// BANDERAS DE EVENTO LoRa (modo no bloqueante — productor: ISR, consumidor: main loop)
// ============================================================================

/**
 * @brief Bandera de recepción LoRa activada por el ISR cuando DIO1 sube (RX_DONE).
 *
 *        El ISR (vía SX1262_IRQ_Handler) la pone en 1 cuando el chip
 *        no está transmitiendo activamente (SX1262_TxActive == 0).
 *        El main loop debe ponerla en 0 antes de consumirla.
 *        Compartida por ambos modos: una RX iniciada con
 *        SX1262_FSK_StartReceiveIT() también señaliza aquí, y se consume con
 *        SX1262_FSK_GetReceivedPacket(). El nombre conserva el prefijo LoRa_
 *        por compatibilidad con la API existente.
 *        Declarada volatile para forzar lectura directa desde RAM y evitar
 *        optimizaciones del compilador que omitan la actualización del ISR.
 *
 * Patrón de uso:
 * @code
 *   uint8_t buf[64], len;
 *   if (SX1262_LoRa_RxDoneFlag) {
 *       SX1262_LoRa_RxDoneFlag = 0;
 *       SX1262_LoRa_GetReceivedPacket(buf, sizeof(buf), &len);
 *   }
 * @endcode
 */
extern volatile uint8_t SX1262_LoRa_RxDoneFlag;

/**
 * @brief Bandera de transmisión activada por el ISR cuando DIO1 sube (TX_DONE).
 *
 *        El ISR (vía SX1262_IRQ_Handler) la pone en 1 cuando el chip
 *        está en modo TX activo (SX1262_TxActive == 1).
 *        El main loop debe ponerla en 0 antes de consumirla.
 *        Compartida por ambos modos: una TX iniciada con
 *        SX1262_FSK_StartTransmitIT() también señaliza aquí, y se consume con
 *        SX1262_FSK_GetTransmitStatus(). El nombre conserva el prefijo LoRa_
 *        por compatibilidad con la API existente.
 *        Declarada volatile para forzar lectura directa desde RAM y evitar
 *        optimizaciones del compilador que omitan la actualización del ISR.
 *
 * Patrón de uso:
 * @code
 *   if (SX1262_LoRa_TxDoneFlag) {
 *       SX1262_LoRa_TxDoneFlag = 0;
 *       SX1262_Status_t result = SX1262_LoRa_GetTransmitStatus();
 *   }
 * @endcode
 */
extern volatile uint8_t SX1262_LoRa_TxDoneFlag;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

// ----------------------------------------------------------------------------
// Inicialización y control genérico del chip
// ----------------------------------------------------------------------------

/**
 * @brief Inicializa el módulo SX1262 con la configuración de pines y parámetros por defecto.
 *
 * @param hspi Puntero al handle del SPI utilizado para comunicarse con el SX1262.
 * @param nss_port Puerto GPIO del pin NSS (Chip Select).
 * @param nss_pin Número de pin GPIO para NSS.
 * @param busy_port Puerto GPIO del pin BUSY.
 * @param busy_pin Número de pin GPIO para BUSY.
 * @param dio_port Puerto GPIO del pin DIO1 (interrupción).
 * @param dio_pin Número de pin GPIO para DIO1.
 * @param rst_port Puerto GPIO del pin RST (Reset).
 * @param rst_pin Número de pin GPIO para RST.
 * @return SX1262_Status_t Estado de la inicialización (OK, ERROR, etc.)
 */
SX1262_Status_t SX1262_Init(
    SPI_HandleTypeDef* hspi,
    GPIO_TypeDef*      nss_port,
    uint16_t           nss_pin,
    GPIO_TypeDef*      busy_port,
    uint16_t           busy_pin,
    GPIO_TypeDef*      dio_port,
    uint16_t           dio_pin,
    GPIO_TypeDef*      rst_port,
    uint16_t           rst_pin
);

/**
 * @brief Desinicializa el módulo SX1262 y lo deja en Sleep de bajo consumo.
 *
 * @details Cancela cualquier TX/RX en curso (Standby RC), entra en Sleep con
 *          arranque en frío (SX126X_SLEEP_START_COLD, consumo mínimo, se pierde
 *          la configuración), limpia las banderas SX1262_LoRa_RxDoneFlag /
 *          SX1262_LoRa_TxDoneFlag y olvida el handle SPI y los pines.
 *          SX1262_Init() lo llama automáticamente si ya estaba inicializado y
 *          vuelve a despertar el chip con un reset por hardware.
 *
 * @note Si el comando SPI de Sleep falla, el módulo se desinicializa igual.
 *       Los pines GPIO y el EXTI de DIO1 no se reconfiguran: siguen a cargo de CubeMX.
 *
 * @return SX1262_Status_t
 *         - SX1262_OK               si se desinicializó correctamente.
 *         - SX1262_NOT_INITIALIZED  si el módulo no está inicializado.
 */
SX1262_Status_t SX1262_DeInit(void);

/**
 * @brief Pone el módulo SX1262 en modo Sleep para consumo mínimo.
 *
 *        En este modo el chip consume el mínimo de corriente. Para despertarlo,
 *        se debe llamar a SX1262_Wakeup() o realizar cualquier operación SPI (NSS low).
 *
 * @param sleep_config Configuración del modo sleep:
 *                     - SX126X_SLEEP_START_WARM: Mantiene configuración (recomendado).
 *                     - SX126X_SLEEP_START_COLD: Pierde configuración (consumo mínimo absoluto).
 *                     - SX126X_SLEEP_RTC_WAKEUP: Permite despertar por tiempo.
 * @return SX1262_Status_t
 */
SX1262_Status_t SX1262_SetSleep(uint8_t sleep_config);

/**
 * @brief Despierta el chip desde el modo Sleep.
 *
 *        Realiza una secuencia de flancos en NSS para activar el regulador interno
 *        del SX1262 y espera a que el pin BUSY se libere.
 *
 * @return SX1262_Status_t
 */
SX1262_Status_t SX1262_Wakeup(void);

/**
 * @brief Manejador de IRQ del SX1262. Llamar desde HAL_GPIO_EXTI_Callback().
 *
 *        Esta función está diseñada para ejecutarse en contexto de
 *        interrupción (ISR). Única responsabilidad: activar la bandera de
 *        evento correcta (TX o RX). NO realiza ninguna comunicación SPI.
 *
 * Ejemplo de integración en main.c:
 * @code
 *   void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
 *       if (GPIO_Pin == DIO_Pin) {
 *           SX1262_IRQ_Handler();
 *       }
 *   }
 * @endcode
 */
void SX1262_IRQ_Handler(void);

// ----------------------------------------------------------------------------
// Transmisión LoRa — Bloqueante
// ----------------------------------------------------------------------------

/**
 * @brief Transmite datos a través del módulo SX1262 en modo LoRa (bloqueante).
 *
 * @param data Puntero al buffer de datos a transmitir
 * @param length Longitud de los datos a transmitir (máximo 255 bytes)
 * @return SX1262_Status_t SX1262_OK si la transmisión fue exitosa,
 *                         SX1262_INVALID_PARAM si data es NULL o length es 0,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_TX_BUSY si hay una TX no bloqueante en curso
 *                         iniciada con SX1262_LoRa_StartTransmitIT(),
 *                         SX1262_TIMEOUT/SX1262_ERROR ante fallos de TX o SPI.
 */
SX1262_Status_t SX1262_LoRa_Transmit(uint8_t* data, uint8_t length);

// ----------------------------------------------------------------------------
// Transmisión LoRa — No Bloqueante (basada en interrupciones EXTI en DIO1)
// ----------------------------------------------------------------------------

/**
 * @brief Inicia la transmisión de un paquete LoRa y retorna inmediatamente.
 *
 *        Configura el chip en modo TX y habilita la interrupción TX_DONE
 *        en DIO1. El evento de transmisión completada se señaliza mediante
 *        SX1262_LoRa_TxDoneFlag, activada desde el ISR a través de
 *        SX1262_IRQ_Handler().
 *
 *        Requiere que DIO1 esté configurado como EXTI flanco de subida
 *        en STM32CubeMX y que HAL_GPIO_EXTI_Callback llame a
 *        SX1262_IRQ_Handler().
 *
 *        No puede llamarse si ya hay una transmisión en curso; en ese
 *        caso retorna SX1262_TX_BUSY.
 *
 * @param data   Puntero al buffer de datos a transmitir.
 * @param length Longitud de los datos (máximo 255 bytes).
 * @return SX1262_Status_t SX1262_OK      si el chip entró en modo TX,
 *                         SX1262_TX_BUSY si ya hay una TX en curso,
 *                         SX1262_INVALID_PARAM si data es NULL o length es 0,
 *                         SX1262_ERROR   si falla SPI o configuración,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_LoRa_StartTransmitIT(uint8_t* data, uint8_t length);

/**
 * @brief Verifica el resultado de la transmisión LoRa tras SX1262_LoRa_TxDoneFlag == 1.
 *
 *        Debe llamarse SOLO desde el main loop cuando SX1262_LoRa_TxDoneFlag == 1.
 *        NO llamar desde el ISR.
 *
 *        Lee el registro IRQ del chip, verifica TX_DONE vs TIMEOUT,
 *        limpia el registro IRQ y libera el semáforo TxActive.
 *
 * @return SX1262_Status_t SX1262_OK      si TX_DONE confirmado,
 *                         SX1262_TIMEOUT si el chip reporta timeout interno,
 *                         SX1262_ERROR   si DIO1 subió sin TX_DONE válido.
 */
SX1262_Status_t SX1262_LoRa_GetTransmitStatus(void);

/**
 * @brief Cancela la transmisión LoRa en curso y regresa el chip al modo Standby RC.
 *
 *        Útil para implementar timeouts de software sin bloquear el CPU:
 *        el main loop puede llamar esta función si SX1262_LoRa_TxDoneFlag no se
 *        activa en el tiempo esperado.
 *
 * @return SX1262_Status_t SX1262_OK    si el chip volvió a Standby,
 *                         SX1262_ERROR si falla la escritura SPI.
 */
SX1262_Status_t SX1262_LoRa_AbortTransmit(void);

// ----------------------------------------------------------------------------
// Recepción LoRa — Bloqueante
// ----------------------------------------------------------------------------

/**
 * @brief Recibe datos a través del módulo SX1262 en modo LoRa (bloqueante).
 *
 * @param data Puntero al buffer donde se almacenarán los datos recibidos
 * @param max_length Capacidad del buffer `data` en bytes. Si el paquete recibido es
 *                   mayor, no se escribe nada en el buffer y se retorna
 *                   SX1262_RX_BUFFER_TOO_SMALL.
 * @param length Puntero a una variable donde se almacenará la longitud de los datos recibidos
 * @param timeout_ms Tiempo máximo de espera para recibir datos (en milisegundos). Si es 0, espera indefinidamente.
 * @return SX1262_Status_t SX1262_OK si se recibió un paquete válido,
 *                         SX1262_INVALID_PARAM si data o length son NULL o max_length es 0,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_RX_BUFFER_TOO_SMALL si el paquete no cabe en `data`
 *                         (*length trae el tamaño real del paquete),
 *                         SX1262_TIMEOUT/SX1262_ERROR ante timeout o fallos de RX/SPI.
 */
SX1262_Status_t SX1262_LoRa_Receive(uint8_t* data, uint8_t max_length, uint8_t* length, uint32_t timeout_ms);

// ----------------------------------------------------------------------------
// Recepción LoRa — No Bloqueante (basada en interrupciones EXTI en DIO1)
// ----------------------------------------------------------------------------

/**
 * @brief Configura el chip en modo RX LoRa continuo y retorna inmediatamente.
 *
 *        El evento de recepción se señaliza mediante SX1262_LoRa_RxDoneFlag,
 *        que es activada desde el ISR a través de SX1262_IRQ_Handler().
 *
 *        Requiere que DIO1 esté configurado como EXTI flanco de subida
 *        en STM32CubeMX y que HAL_GPIO_EXTI_Callback llame a SX1262_IRQ_Handler().
 *
 * @return SX1262_Status_t SX1262_OK si el chip entró en modo RX,
 *                         SX1262_TX_BUSY si hay una TX IT en vuelo,
 *                         SX1262_RX_BUSY si ya hay una RX IT (RX continuo) en curso,
 *                         SX1262_ERROR si falla SPI,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_LoRa_StartReceiveIT(void);

/**
 * @brief Lee el payload del paquete LoRa recibido.
 *
 *        Debe llamarse SOLO desde el main loop cuando SX1262_LoRa_RxDoneFlag == 1.
 *        NO llamar desde el ISR.
 *
 *        Lee el registro IRQ del chip, verifica RX_DONE vs TIMEOUT/CRC_ERR,
 *        obtiene el offset y tamaño del paquete con GetRxBufferStatus,
 *        lee el payload con ReadBuffer y limpia el registro IRQ.
 *
 * @param data   Puntero al buffer donde se almacenarán los datos recibidos.
 * @param max_length Capacidad del buffer `data` en bytes. El SX1262 puede entregar
 *                   hasta 255 bytes y el tamaño lo decide el emisor, por lo que este
 *                   límite es la única protección contra un desbordamiento de RAM.
 * @param length Puntero donde se escribirá la longitud del paquete (bytes).
 * @return SX1262_Status_t SX1262_OK si el paquete es válido,
 *                         SX1262_INVALID_PARAM si data o length son NULL o max_length es 0,
 *                         SX1262_TIMEOUT si el IRQ indica timeout interno del chip,
 *                         SX1262_RX_BUFFER_TOO_SMALL si el paquete no cabe en `data`
 *                         (*length trae el tamaño real del paquete; el buffer no se toca),
 *                         SX1262_ERROR si hay CRC, header inválido o fallo SPI.
 */
SX1262_Status_t SX1262_LoRa_GetReceivedPacket(uint8_t* data, uint8_t max_length, uint8_t* length);

/**
 * @brief Cancela la recepción LoRa en curso y regresa el chip al modo Standby RC.
 *
 *        Útil para implementar timeouts de software sin bloquear el CPU:
 *        el main loop puede llamar esta función si SX1262_LoRa_RxDoneFlag no se
 *        activa en el tiempo esperado.
 *
 * @return SX1262_Status_t SX1262_OK si el chip volvió a Standby,
 *                         SX1262_ERROR si falla la escritura SPI.
 */
SX1262_Status_t SX1262_LoRa_AbortReceive(void);

// ----------------------------------------------------------------------------
// Detección de actividad en el canal (CAD) — LoRa
// ----------------------------------------------------------------------------

/**
 * @brief Ejecuta una detección de actividad en el canal (CAD) y reporta si hay
 *        una señal LoRa presente. Operación bloqueante.
 *
 *        El chip busca la correlación con un preámbulo LoRa durante 2 símbolos y
 *        vuelve solo a Standby RC (cadExitMode = CAD_ONLY). Es mucho más rápido y
 *        barato en energía que armar una RX completa, por lo que es la primitiva
 *        habitual para "listen before talk": comprobar que el canal está libre
 *        antes de llamar a SX1262_LoRa_Transmit().
 *
 *        El tiempo de espera se calcula internamente a partir del SF y el BW
 *        activos, así que la llamada nunca se cuelga aunque DIO1 no suba.
 *
 *        IMPORTANTE: el CAD fuerza Standby RC, lo que cancela cualquier RX
 *        continuo armado con SX1262_LoRa_StartReceiveIT(). Tras el CAD hay que
 *        rearmar la recepción si se quiere seguir escuchando. Requiere que el
 *        chip esté en modo LoRa: el CAD no existe en GFSK.
 *
 *        La sensibilidad (cadDetPeak / cadDetMin) se deriva del SF configurado
 *        según la nota de aplicación de Semtech AN1200.48.
 *
 * @param activity_detected Puntero donde se escribe true si se detectó actividad
 *                          en el canal, false si el canal está libre. Solo es
 *                          válido cuando la función retorna SX1262_OK.
 * @return SX1262_Status_t SX1262_OK si el CAD se completó,
 *                         SX1262_INVALID_PARAM si activity_detected es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_TX_BUSY si hay una TX IT en vuelo,
 *                         SX1262_TIMEOUT si DIO1 no subió en el plazo calculado,
 *                         SX1262_ERROR si no se ha llamado a
 *                         SX1262_LoRa_ApplyConfig() o ante fallos de SPI.
 *
 * Patrón de uso (listen before talk):
 * @code
 *   bool busy;
 *   if (SX1262_LoRa_ChannelActivityDetection(&busy) == SX1262_OK && !busy) {
 *       SX1262_LoRa_Transmit(buf, len);
 *   }
 * @endcode
 */
SX1262_Status_t SX1262_LoRa_ChannelActivityDetection(bool *activity_detected);

// ----------------------------------------------------------------------------
// Configuración y telemetría LoRa
// ----------------------------------------------------------------------------

/**
 * @brief Aplica la configuración de red y modulación LoRa al chip
 *
 * @param config Puntero a la estructura de configuración (lora_config_t)
 * @return SX1262_Status_t SX1262_OK si la configuración se aplicó,
 *                         SX1262_INVALID_PARAM si config es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_LoRa_ApplyConfig(const lora_config_t *config);

/**
 * @brief Retorna una copia de la configuración LoRa actualmente aplicada al chip.
 *
 *        No realiza ninguna comunicación SPI. Refleja el estado enviado en la
 *        última llamada exitosa a SX1262_LoRa_ApplyConfig(). El campo config_pending
 *        de la copia es true si el chip se cambió después a GFSK con
 *        SX1262_FSK_ApplyConfig().
 *
 * @param config    Puntero a la estructura donde se copiará la configuración actual.
 * @return SX1262_Status_t SX1262_OK si se copió la configuración,
 *                         SX1262_INVALID_PARAM si config es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_LoRa_GetConfig(lora_config_t *config);

/**
 * @brief Obtiene el RSSI y el SNR del último paquete LoRa recibido en una sola lectura.
 *
 *        Usa el comando GetPacketStatus (0x14), que devuelve ambas métricas en la
 *        misma respuesta SPI: RSSI [dBm] = -RssiPkt / 2 y SNR [dB] = SnrPkt / 4,
 *        según el datasheet SX1262 §13.5.3. Debe llamarse justo después de una
 *        recepción exitosa.
 *
 *        Cualquiera de los dos punteros puede ser NULL si esa métrica no interesa,
 *        pero no ambos a la vez.
 *
 * @param rssi_dbm  Puntero donde se almacenará el RSSI en dBm (valor negativo típico),
 *                  o NULL para omitirlo.
 * @param snr_db    Puntero donde se almacenará el SNR en dB (puede ser negativo),
 *                  o NULL para omitirlo.
 * @return SX1262_Status_t SX1262_OK si se obtuvieron las métricas solicitadas,
 *                         SX1262_INVALID_PARAM si ambos punteros son NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_LoRa_GetPacketStatus(int16_t *rssi_dbm, int8_t *snr_db);

/**
 * @brief Obtiene el RSSI del último paquete LoRa recibido.
 *
 *        Envoltorio sobre SX1262_LoRa_GetPacketStatus(). Si también necesitas el SNR,
 *        llama directamente a esa función para ahorrar una transacción SPI.
 *
 * @param rssi_dbm  Puntero donde se almacenará el RSSI en dBm (valor negativo típico).
 * @return SX1262_Status_t SX1262_OK si se obtuvo el RSSI,
 *                         SX1262_INVALID_PARAM si rssi_dbm es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_LoRa_GetRSSI(int16_t *rssi_dbm);

/**
 * @brief Obtiene el SNR del último paquete LoRa recibido.
 *
 *        Envoltorio sobre SX1262_LoRa_GetPacketStatus(). Si también necesitas el RSSI,
 *        llama directamente a esa función para ahorrar una transacción SPI.
 *
 * @param snr_db    Puntero donde se almacenará el SNR en dB (puede ser negativo).
 * @return SX1262_Status_t SX1262_OK si se obtuvo el SNR,
 *                         SX1262_INVALID_PARAM si snr_db es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_LoRa_GetSNR(int8_t *snr_db);

/**
 * @brief Obtiene el RSSI instantáneo del canal, medido en el momento de la llamada.
 *
 *        Usa el comando GetRssiInst (0x15), que devuelve un único byte RssiInst:
 *        RSSI [dBm] = -RssiInst / 2, según el datasheet SX1262 §13.5.2. A diferencia
 *        de SX1262_LoRa_GetRSSI(), no depende de una recepción previa: mide la
 *        potencia presente en el canal en ese instante, por lo que es la función
 *        adecuada para un escáner de espectro o para detectar canal ocupado.
 *
 *        El comando solo es válido con el chip en modo RX. Debe llamarse tras iniciar
 *        una recepción (SX1262_LoRa_StartReceiveIT() o SX1262_FSK_StartReceiveIT());
 *        en STDBY o SLEEP la lectura no es significativa.
 *
 *        Es independiente del tipo de paquete: funciona igual en LoRa y en FSK.
 *
 * @param rssi_dbm  Puntero donde se almacenará el RSSI en dBm (valor negativo típico).
 * @return SX1262_Status_t SX1262_OK si se obtuvo el RSSI,
 *                         SX1262_INVALID_PARAM si rssi_dbm es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_GetRSSIInst(int16_t *rssi_dbm);

/**
 * @brief Obtiene el RSSI del último paquete FSK recibido.
 *
 *        Usa GetPacketStatus (0x14), que en FSK devuelve RxStatus, RssiSync y RssiAvg;
 *        se reporta RssiSync: RSSI [dBm] = -RssiSync / 2 (datasheet SX1262 §13.5.3).
 *        Debe llamarse justo después de una recepción exitosa. FSK no tiene SNR.
 *
 * @param rssi_dbm  Puntero donde se almacenará el RSSI en dBm (valor negativo típico).
 * @return SX1262_Status_t SX1262_OK si se obtuvo el RSSI,
 *                         SX1262_INVALID_PARAM si rssi_dbm es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_FSK_GetRSSI(int16_t *rssi_dbm);

// ----------------------------------------------------------------------------
// Configuración FSK/GFSK
// ----------------------------------------------------------------------------

// ----------------------------------------------------------------------------
// Transmisión FSK — Bloqueante
// ----------------------------------------------------------------------------

/**
 * @brief Transmite datos a través del módulo SX1262 en modo FSK (bloqueante).
 *
 * @param data Puntero al buffer de datos a transmitir
 * @param length Longitud de los datos a transmitir (máximo 255 bytes)
 * @return SX1262_Status_t SX1262_OK si la transmisión fue exitosa,
 *                         SX1262_INVALID_PARAM si data es NULL o length es 0,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_TX_BUSY si hay una TX no bloqueante en curso
 *                         iniciada con SX1262_FSK_StartTransmitIT(),
 *                         SX1262_TIMEOUT/SX1262_ERROR ante fallos de TX o SPI.
 */
SX1262_Status_t SX1262_FSK_Transmit(uint8_t* data, uint8_t length);

// ----------------------------------------------------------------------------
// Transmisión FSK — No Bloqueante (basada en interrupciones EXTI en DIO1)
// ----------------------------------------------------------------------------

/**
 * @brief Inicia la transmisión de un paquete FSK y retorna inmediatamente.
 *
 *        Configura el chip en modo TX y habilita la interrupción TX_DONE
 *        en DIO1. El evento de transmisión completada se señaliza mediante
 *        SX1262_LoRa_TxDoneFlag, activada desde el ISR a través de
 *        SX1262_IRQ_Handler(). La bandera es común a ambos modos: conserva el
 *        prefijo LoRa_ por compatibilidad con la API existente.
 *
 *        Requiere que DIO1 esté configurado como EXTI flanco de subida
 *        en STM32CubeMX, que HAL_GPIO_EXTI_Callback llame a
 *        SX1262_IRQ_Handler(), y que el chip esté en modo GFSK: llamar antes a
 *        SX1262_FSK_ApplyConfig().
 *
 *        No puede llamarse si ya hay una transmisión en curso; en ese
 *        caso retorna SX1262_TX_BUSY.
 *
 * @param data   Puntero al buffer de datos a transmitir.
 * @param length Longitud de los datos (máximo 255 bytes). En longitud fija
 *               (fixed_length = true) debe ser igual a payload_len.
 * @return SX1262_Status_t SX1262_OK      si el chip entró en modo TX,
 *                         SX1262_TX_BUSY si ya hay una TX en curso,
 *                         SX1262_INVALID_PARAM si data es NULL, length es 0 o,
 *                                        en longitud fija, length != payload_len,
 *                         SX1262_ERROR   si falla SPI o si no se ha llamado a
 *                                        SX1262_FSK_ApplyConfig(),
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 *
 * Patrón de uso:
 * @code
 *   SX1262_FSK_StartTransmitIT(buf, len);
 *   // ... el CPU queda libre ...
 *   if (SX1262_LoRa_TxDoneFlag) {
 *       SX1262_LoRa_TxDoneFlag = 0;
 *       SX1262_Status_t result = SX1262_FSK_GetTransmitStatus();
 *   }
 * @endcode
 */
SX1262_Status_t SX1262_FSK_StartTransmitIT(uint8_t* data, uint8_t length);

/**
 * @brief Verifica el resultado de la transmisión FSK tras SX1262_LoRa_TxDoneFlag == 1.
 *
 *        Debe llamarse SOLO desde el main loop cuando SX1262_LoRa_TxDoneFlag == 1.
 *        NO llamar desde el ISR.
 *
 *        Lee el registro IRQ del chip, verifica TX_DONE vs TIMEOUT,
 *        limpia el registro IRQ y libera el semáforo TxActive.
 *
 * @return SX1262_Status_t SX1262_OK      si TX_DONE confirmado,
 *                         SX1262_TIMEOUT si el chip reporta timeout interno,
 *                         SX1262_ERROR   si DIO1 subió sin TX_DONE válido,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_FSK_GetTransmitStatus(void);

/**
 * @brief Cancela la transmisión FSK en curso y regresa el chip al modo Standby RC.
 *
 *        Útil para implementar timeouts de software sin bloquear el CPU:
 *        el main loop puede llamar esta función si SX1262_LoRa_TxDoneFlag no se
 *        activa en el tiempo esperado.
 *
 * @return SX1262_Status_t SX1262_OK    si el chip volvió a Standby,
 *                         SX1262_ERROR si falla la escritura SPI,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_FSK_AbortTransmit(void);

// ----------------------------------------------------------------------------
// Recepción FSK — Bloqueante
// ----------------------------------------------------------------------------

/**
 * @brief Recibe datos a través del módulo SX1262 en modo FSK (bloqueante).
 *
 *        Arma el chip en modo RX y bloquea hasta que DIO1 sube (RX_DONE,
 *        timeout de chip o error) o hasta agotar el timeout de software.
 *        Requiere que el chip esté en modo GFSK: llamar antes a
 *        SX1262_FSK_ApplyConfig().
 *
 * @param data Puntero al buffer donde se almacenarán los datos recibidos.
 * @param max_length Capacidad del buffer `data` en bytes. En longitud variable el
 *                   emisor decide el tamaño (hasta 255 bytes), así que este límite
 *                   es la única protección contra un desbordamiento de RAM.
 * @param length Puntero a una variable donde se almacenará la longitud de los datos recibidos.
 * @param timeout_ms Tiempo máximo de espera para recibir datos (en milisegundos). Si es 0, espera indefinidamente.
 * @return SX1262_Status_t SX1262_OK si se recibió un paquete válido,
 *                         SX1262_INVALID_PARAM si data o length son NULL o max_length es 0,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_RX_BUFFER_TOO_SMALL si el paquete no cabe en `data`
 *                         (*length trae el tamaño real del paquete),
 *                         SX1262_ERROR si no se ha llamado a SX1262_FSK_ApplyConfig()
 *                         o ante CRC/fallos de RX/SPI,
 *                         SX1262_TIMEOUT ante timeout de chip o de software.
 */
SX1262_Status_t SX1262_FSK_Receive(uint8_t* data, uint8_t max_length, uint8_t* length, uint32_t timeout_ms);

// ----------------------------------------------------------------------------
// Recepción FSK — No Bloqueante (basada en interrupciones EXTI en DIO1)
// ----------------------------------------------------------------------------

/**
 * @brief Configura el chip en modo RX FSK continuo y retorna inmediatamente.
 *
 *        El evento de recepción se señaliza mediante SX1262_LoRa_RxDoneFlag
 *        (bandera compartida por ambos modos, ver su documentación), que es
 *        activada desde el ISR a través de SX1262_IRQ_Handler(). El payload
 *        se consume con SX1262_FSK_GetReceivedPacket(). Requiere que el chip
 *        esté en modo GFSK: llamar antes a SX1262_FSK_ApplyConfig().
 *
 *        Requiere que DIO1 esté configurado como EXTI flanco de subida
 *        en STM32CubeMX y que HAL_GPIO_EXTI_Callback llame a SX1262_IRQ_Handler().
 *
 * Patrón de uso:
 * @code
 *   uint8_t buf[64], len;
 *   SX1262_FSK_StartReceiveIT();
 *   // ... en el main loop:
 *   if (SX1262_LoRa_RxDoneFlag) {
 *       SX1262_LoRa_RxDoneFlag = 0;
 *       SX1262_FSK_GetReceivedPacket(buf, sizeof(buf), &len);
 *   }
 * @endcode
 *
 * @return SX1262_Status_t SX1262_OK si el chip entró en modo RX,
 *                         SX1262_TX_BUSY si hay una TX IT en vuelo,
 *                         SX1262_RX_BUSY si ya hay una RX IT (RX continuo) en curso,
 *                         SX1262_ERROR si falla SPI o si no se ha llamado a
 *                         SX1262_FSK_ApplyConfig(),
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_FSK_StartReceiveIT(void);

/**
 * @brief Lee el payload del paquete FSK recibido.
 *
 *        Debe llamarse SOLO desde el main loop cuando SX1262_LoRa_RxDoneFlag == 1
 *        (bandera compartida por ambos modos, ver su documentación).
 *        NO llamar desde el ISR.
 *
 *        Lee el registro IRQ del chip, verifica RX_DONE vs TIMEOUT/CRC_ERR,
 *        obtiene el offset y tamaño del paquete con GetRxBufferStatus,
 *        lee el payload con ReadBuffer y limpia el registro IRQ. Envoltorio
 *        sobre el mismo lector interno que SX1262_LoRa_GetReceivedPacket(),
 *        que es agnóstico al modo de modulación.
 *
 * @param data   Puntero al buffer donde se almacenarán los datos recibidos.
 * @param max_length Capacidad del buffer `data` en bytes. En longitud variable el
 *                   emisor decide el tamaño (hasta 255 bytes), así que este límite
 *                   es la única protección contra un desbordamiento de RAM.
 * @param length Puntero donde se escribirá la longitud del paquete (bytes).
 * @return SX1262_Status_t SX1262_OK si el paquete es válido,
 *                         SX1262_INVALID_PARAM si data o length son NULL o max_length es 0,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_TIMEOUT si el IRQ indica timeout interno del chip,
 *                         SX1262_RX_BUFFER_TOO_SMALL si el paquete no cabe en `data`
 *                         (*length trae el tamaño real del paquete; el buffer no se toca),
 *                         SX1262_ERROR si hay CRC, header inválido o fallo SPI.
 */
SX1262_Status_t SX1262_FSK_GetReceivedPacket(uint8_t* data, uint8_t max_length, uint8_t* length);

/**
 * @brief Cancela la recepción FSK en curso y regresa el chip al modo Standby RC.
 *
 *        Útil para implementar timeouts de software sin bloquear el CPU:
 *        el main loop puede llamar esta función si SX1262_LoRa_RxDoneFlag no se
 *        activa en el tiempo esperado. Envoltorio sobre el mismo aborto interno
 *        que SX1262_LoRa_AbortReceive(), que es agnóstico al modo de modulación.
 *
 * @return SX1262_Status_t SX1262_OK si el chip volvió a Standby,
 *                         SX1262_ERROR si falla la escritura SPI,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_FSK_AbortReceive(void);

/**
 * @brief Aplica la configuración de modulación FSK/GFSK al chip.
 *
 *        Cambia el packet type del chip a GFSK (SX126X_PACKET_TYPE_GFSK).
 *        LoRa y FSK son modos mutuamente excluyentes: tras llamar a esta
 *        función, el chip queda en modo GFSK hasta que se llame a
 *        SX1262_LoRa_ApplyConfig() para volver a LoRa. Mientras el chip esté
 *        en GFSK, SX1262_LoRa_StartTransmitIT/StartReceiveIT/Receive/
 *        ChannelActivityDetection devuelven SX1262_ERROR (y viceversa: tras
 *        SX1262_LoRa_ApplyConfig() las SX1262_FSK_* devuelven SX1262_ERROR).
 *
 * @param config Puntero a la estructura de configuración (fsk_config_t)
 * @return SX1262_Status_t SX1262_OK si la configuración se aplicó,
 *                         SX1262_INVALID_PARAM si config es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó,
 *                         SX1262_ERROR ante fallos de SPI.
 */
SX1262_Status_t SX1262_FSK_ApplyConfig(fsk_config_t *config);

/**
 * @brief Retorna una copia de la configuración FSK actualmente aplicada al chip.
 *
 *        No realiza ninguna comunicación SPI. Refleja el estado enviado en la
 *        última llamada exitosa a SX1262_FSK_ApplyConfig(), o los valores por
 *        defecto cacheados durante SX1262_Init() si aún no se ha aplicado
 *        ninguna configuración FSK. El campo config_pending de la copia es
 *        true si el chip no está en GFSK (nunca se llamó a
 *        SX1262_FSK_ApplyConfig() o se volvió a LoRa después).
 *
 * @param config Puntero a la estructura donde se copiará la configuración actual.
 * @return SX1262_Status_t SX1262_OK si se copió la configuración,
 *                         SX1262_INVALID_PARAM si config es NULL,
 *                         SX1262_NOT_INITIALIZED si no se inicializó.
 */
SX1262_Status_t SX1262_FSK_GetConfig(fsk_config_t *config);

// ----------------------------------------------------------------------------
// Diagnóstico
// ----------------------------------------------------------------------------

/**
 * @brief Retorna el último registro IRQ leído al consumir un evento RX.
 *
 *        No realiza comunicación SPI: devuelve el valor cacheado durante la
 *        última llamada a SX1262_LoRa_GetReceivedPacket() /
 *        SX1262_FSK_GetReceivedPacket(). Pensado para diagnosticar por qué una
 *        recepción no devolvió SX1262_OK: los bits se interpretan con las
 *        macros SX126X_IRQ_* (RX_DONE, CRC_ERR, TIMEOUT, etc.).
 *
 * @return uint16_t Registro IRQ (bits SX126X_IRQ_*), 0 si aún no hubo ninguna RX.
 */
uint16_t SX1262_GetLastIrqStatus(void);

#ifdef __cplusplus
}
#endif

#endif /* SX1262_H */
