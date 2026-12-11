/**
 * @file HC05.c
 *
 * @brief Implementación de la librería para el módulo Bluetooth HC-05 mediante UART en STM32.
 *
 * @author Daniel Ruiz
 * @date Diciembre 10, 2026
 * @version 2.0.0
 */

#include "HC05.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// MACROS PRIVADAS
// ============================================================================

#define HC05_RESPONSE_TIMEOUT_MS    1000U   /**< Tiempo máximo esperando la respuesta a un comando AT */
#define HC05_BYTE_TIMEOUT_MS        50U     /**< Timeout de lectura de cada byte de la respuesta */
#define HC05_INIT_PASSES            2U      /**< Pasadas de "AT" por todos los baudrates en HC05_Init */

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static UART_HandleTypeDef*  HC05_huart       = NULL; /**< UART conectada al módulo */
static GPIO_TypeDef*        HC05_EnPort      = NULL; /**< Puerto del pin EN/KEY */
static uint16_t             HC05_EnPin       = 0U;   /**< Pin EN/KEY */
static GPIO_TypeDef*        HC05_PowerPort   = NULL; /**< Puerto del pin de alimentación */
static uint16_t             HC05_PowerPin    = 0U;   /**< Pin de alimentación */
static uint8_t              HC05_ATMode      = 0U;   /**< 1 en modo AT, 0 en modo datos */
static uint8_t              HC05_Initialized = 0U;   /**< Bandera de módulo inicializado */

/* Recepción por IT en modo datos: el ISR escribe en Head y el código principal lee
 * en Tail (un productor, un consumidor). Volatile también el buffer para que el
 * compilador no reordene la escritura del byte después de la de Head */
static volatile uint8_t     HC05_RxBuffer[HC05_RX_BUFFER_SIZE];  /**< Buffer circular de modo datos */
static volatile uint16_t    HC05_RxHead      = 0U;   /**< Siguiente posición a escribir (ISR) */
static volatile uint16_t    HC05_RxTail      = 0U;   /**< Siguiente posición a leer */
static volatile uint32_t    HC05_RxTick      = 0U;   /**< HAL_GetTick() del último byte recibido */
static volatile uint8_t     HC05_RxActive    = 0U;   /**< 1 con la recepción por IT armada */
static uint8_t              HC05_RxByte;             /**< Destino de HAL_UART_Receive_IT */

/** Baudrates de AT+UART, en el orden en que HC05_Init los prueba: 38400 es el modo AT
 *  del HC-05 original; en clones el modo AT usa el baudrate configurado con AT+UART */
static const uint32_t HC05_Baudrates[] = { HC05_AT_BAUDRATE, 9600U, 115200U, 57600U, 19200U, 4800U, 2400U, 1200U };
#define HC05_BAUDRATE_COUNT (sizeof(HC05_Baudrates) / sizeof(HC05_Baudrates[0]))

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

/**
 * @brief Transmite por la UART. Punto donde se traduce el HAL en TX.
 *
 * @return HC05_Status_t Estado de la operación.
 */
static HC05_Status_t hc05_Transmit(const uint8_t* data, uint16_t size, uint32_t timeout)
{
    HAL_StatusTypeDef hal = HAL_UART_Transmit(HC05_huart, (uint8_t*)data, size, timeout);

    if (hal == HAL_TIMEOUT) { return HC05_TIMEOUT; }
    if (hal != HAL_OK)      { return HC05_ERROR;   }

    return HC05_OK;
}

/**
 * @brief Recibe por la UART. Punto donde se traduce el HAL en RX.
 *
 * @return HC05_Status_t Estado de la operación.
 */
static HC05_Status_t hc05_Receive(uint8_t* data, uint16_t size, uint32_t timeout)
{
    HAL_StatusTypeDef hal = HAL_UART_Receive(HC05_huart, data, size, timeout);

    if (hal == HAL_TIMEOUT) { return HC05_TIMEOUT; }
    if (hal != HAL_OK)      { return HC05_ERROR;   }

    return HC05_OK;
}

/**
 * @brief Descarta los bytes pendientes en la UART.
 */
static void hc05_FlushUART(void)
{
    uint8_t dummy;
    while (hc05_Receive(&dummy, 1U, 10U) == HC05_OK) { }
}

/**
 * @brief Reconfigura la UART (8N1, sin control de flujo) al baudrate indicado.
 *
 * @return HC05_Status_t Estado de la operación.
 */
static HC05_Status_t hc05_ConfigUART(uint32_t baudrate)
{
    // Se ignora a propósito: solo resetea el estado anterior para un Init limpio
    (void)HAL_UART_DeInit(HC05_huart);

    HC05_huart->Init.BaudRate     = baudrate;
    HC05_huart->Init.WordLength   = UART_WORDLENGTH_8B;
    HC05_huart->Init.StopBits     = UART_STOPBITS_1;
    HC05_huart->Init.Parity       = UART_PARITY_NONE;
    HC05_huart->Init.Mode         = UART_MODE_TX_RX;
    HC05_huart->Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    HC05_huart->Init.OverSampling = UART_OVERSAMPLING_16;

    HAL_StatusTypeDef hal = HAL_UART_Init(HC05_huart);
    if (hal == HAL_TIMEOUT) { return HC05_TIMEOUT; }
    if (hal != HAL_OK)      { return HC05_ERROR;   }

    // Limpiar basura que llegue tras reconfigurar
    HAL_Delay(100U);
    hc05_FlushUART();

    return HC05_OK;
}

/**
 * @brief Pone EN en alto (modo AT al arrancar).
 */
static void hc05_EnterATMode(void)
{
    if ((HC05_EnPort != NULL) && (HC05_EnPin != 0U))
    {
        HAL_GPIO_WritePin(HC05_EnPort, HC05_EnPin, GPIO_PIN_SET);
        HAL_Delay(500U);
    }

    HC05_ATMode = 1U;
}

/**
 * @brief Pone EN en bajo (modo datos al arrancar).
 */
static void hc05_ExitATMode(void)
{
    if ((HC05_EnPort != NULL) && (HC05_EnPin != 0U))
    {
        HAL_GPIO_WritePin(HC05_EnPort, HC05_EnPin, GPIO_PIN_RESET);
        HAL_Delay(500U);
    }

    HC05_ATMode = 0U;
}

/**
 * @brief Indica si la alimentación del módulo se controla desde el MCU.
 */
static uint8_t hc05_HasPower(void)
{
    return ((HC05_PowerPort != NULL) && (HC05_PowerPin != 0U)) ? 1U : 0U;
}

/**
 * @brief Corta VCC del módulo. Antes libera la UART (TX queda como entrada flotante):
 *        si no, el TX en alto alimenta el módulo a medias por RXD y no se reinicia.
 */
static void hc05_PowerOff(void)
{
    (void)HAL_UART_DeInit(HC05_huart);
    HAL_GPIO_WritePin(HC05_PowerPort, HC05_PowerPin, GPIO_PIN_RESET);
}

/**
 * @brief Reinicia el módulo cortando VCC y lo arranca con EN en el nivel indicado.
 *        La UART queda liberada: hay que llamar a hc05_ConfigUART después.
 *
 * @param en GPIO_PIN_SET para arrancar en modo AT, GPIO_PIN_RESET para modo datos.
 */
static void hc05_PowerCycle(GPIO_PinState en)
{
    uint8_t has_en = ((HC05_EnPort != NULL) && (HC05_EnPin != 0U)) ? 1U : 0U;

    hc05_PowerOff();
    // EN en alto mientras no hay VCC también alimenta el módulo a medias (por KEY)
    if (has_en) { HAL_GPIO_WritePin(HC05_EnPort, HC05_EnPin, GPIO_PIN_RESET); }
    HAL_Delay(500U);
    if (has_en) { HAL_GPIO_WritePin(HC05_EnPort, HC05_EnPin, en); }
    HAL_GPIO_WritePin(HC05_PowerPort, HC05_PowerPin, GPIO_PIN_SET);
    HAL_Delay(1500U);   // Esperar el arranque
}

/**
 * @brief Arma la recepción por IT de modo datos con el buffer circular vacío.
 *
 * @return HC05_Status_t ERROR si la HAL no pudo armar la recepción.
 */
static HC05_Status_t hc05_StartRx(void)
{
    HC05_RxHead = 0U;
    HC05_RxTail = 0U;
    HC05_RxTick = HAL_GetTick();

    // Si llegó algo desde el último flush, ORE ya está activo y la HAL del F4 lo
    // trata como error bloqueante: abortaría la recepción nada más armarla
    __HAL_UART_CLEAR_OREFLAG(HC05_huart);

    // Activa antes de armar: el primer byte puede llegar antes de que Receive_IT retorne
    HC05_RxActive = 1U;
    if (HAL_UART_Receive_IT(HC05_huart, &HC05_RxByte, 1U) != HAL_OK)
    {
        HC05_RxActive = 0U;
        return HC05_ERROR;
    }

    return HC05_OK;
}

/**
 * @brief Desarma la recepción por IT. Obligatorio antes de HAL_UART_DeInit: este
 *        deja RXNEIE activo y, tras el siguiente HAL_UART_Init, la IRQ se dispararía sin fin.
 */
static void hc05_StopRx(void)
{
    if (HC05_RxActive != 1U) { return; }

    HC05_RxActive = 0U;     // Antes de abortar: los callbacks ya no rearman
    (void)HAL_UART_AbortReceive_IT(HC05_huart);
}

/**
 * @brief Bytes pendientes en el buffer circular.
 */
static uint16_t hc05_RxCount(void)
{
    return (uint16_t)((HC05_RxHead + HC05_RX_BUFFER_SIZE - HC05_RxTail) % HC05_RX_BUFFER_SIZE);
}

/**
 * @brief Saca count bytes del buffer circular (count <= hc05_RxCount()).
 */
static void hc05_RxRead(uint8_t* data, uint16_t count)
{
    uint16_t tail = HC05_RxTail;

    for (uint16_t i = 0U; i < count; i++)
    {
        data[i] = HC05_RxBuffer[tail];
        tail = (uint16_t)((tail + 1U) % HC05_RX_BUFFER_SIZE);
    }

    HC05_RxTail = tail;     // Se publica al final: el ISR no reutiliza huecos aún sin leer
}

/**
 * @brief Pone EN en bajo, apaga la alimentación (si se controla) y olvida el hardware.
 */
static void hc05_Release(void)
{
    hc05_StopRx();
    hc05_ExitATMode();

    if (hc05_HasPower()) { hc05_PowerOff(); }

    HC05_huart       = NULL;
    HC05_EnPort      = NULL;
    HC05_EnPin       = 0U;
    HC05_PowerPort   = NULL;
    HC05_PowerPin    = 0U;
    HC05_Initialized = 0U;
}

/**
 * @brief Indica si el baudrate es uno de los que admite AT+UART.
 *
 * @return 1 si es válido, 0 en caso contrario.
 */
static uint8_t hc05_IsValidBaudrate(uint32_t baudrate)
{
    for (uint8_t i = 0U; i < HC05_BAUDRATE_COUNT; i++)
    {
        if (baudrate == HC05_Baudrates[i]) { return 1U; }
    }

    return 0U;
}

/**
 * @brief Convierte una dirección "NAP:UAP:LAP" o "NAP,UAP,LAP" al formato de AT+BIND.
 *
 * Campos hexadecimales de hasta 4, 2 y 6 dígitos (el módulo omite ceros a la
 * izquierda en AT+ADDR?). Los separadores se reescriben como ','.
 *
 * @param address  Dirección de entrada.
 * @param[out] out Buffer de al menos 15 bytes ("1234,56,abcdef" + '\0').
 *
 * @return 1 si la dirección es válida, 0 en caso contrario.
 */
static uint8_t hc05_FormatBindAddress(const char* address, char* out)
{
    static const uint8_t max_digits[3] = { 4U, 2U, 6U };
    uint8_t field  = 0U;
    uint8_t digits = 0U;
    size_t  i;

    for (i = 0U; address[i] != '\0'; i++)
    {
        char c = address[i];

        if ((c == ':') || (c == ','))
        {
            if ((digits == 0U) || (++field > 2U)) { return 0U; }
            digits = 0U;
            out[i] = ',';
        }
        else if (isxdigit((unsigned char)c) && (++digits <= max_digits[field]))
        {
            out[i] = c;
        }
        else
        {
            return 0U;
        }
    }

    if ((field != 2U) || (digits == 0U)) { return 0U; }

    out[i] = '\0';
    return 1U;
}

/**
 * @brief Indica si una línea de respuesta es el "OK" final.
 *
 * Vale "OK" sola o " OK" al final (clones que lo ponen tras el valor). Así
 * "+NAME:BOOK" no se toma por OK.
 *
 * @return 1 si la línea termina la respuesta con éxito, 0 en caso contrario.
 */
static uint8_t hc05_LineIsOK(const char* line)
{
    size_t len = strcspn(line, "\r\n");

    if ((len < 2U) || (strncmp(&line[len - 2U], "OK", 2U) != 0)) { return 0U; }

    return ((len == 2U) || (line[len - 3U] == ' ')) ? 1U : 0U;
}

/**
 * @brief Envía un comando AT y lee la respuesta hasta la línea "OK" o "ERROR".
 *
 * @param command       Comando sin "\r\n".
 * @param[out] response Buffer de respuesta (terminado en '\0').
 * @param response_size Tamaño del buffer de respuesta.
 *
 * @return HC05_Status_t OK si llegó la línea "OK", ERROR si una línea contiene "ERROR", empieza por "FAIL" o falló la UART,
 *         TIMEOUT si no llegó ninguna.
 */
static HC05_Status_t hc05_SendCommand(const char* command, char* response, uint16_t response_size)
{
    if (HC05_ATMode != 1U) { return HC05_WRONG_MODE; }

    char full_command[HC05_BUFFER_SIZE];
    int len = snprintf(full_command, sizeof(full_command), "%s\r\n", command);
    if ((len < 0) || ((size_t)len >= sizeof(full_command))) { return HC05_INVALID_PARAM; }

    memset(response, 0, response_size);
    hc05_FlushUART();

    HC05_Status_t status = hc05_Transmit((const uint8_t*)full_command, (uint16_t)len, HC05_TIMEOUT_MS);
    if (status != HC05_OK) { return status; }

    uint16_t idx = 0U;
    uint16_t line_start = 0U;
    uint8_t  ch;
    uint32_t start = HAL_GetTick();

    // Se lee hasta la línea final ("OK" o "ERROR"), sin contar líneas: algunos clones
    // envían el valor y el OK en la misma línea ("+ADDR=6C:A4:9C:1D:23:4F OK")
    while ((HAL_GetTick() - start) < HC05_RESPONSE_TIMEOUT_MS)
    {
        HC05_Status_t rx = hc05_Receive(&ch, 1U, HC05_BYTE_TIMEOUT_MS);
        if (rx == HC05_TIMEOUT) { continue; }
        if (rx != HC05_OK)      { return rx; }

        if (idx < (response_size - 1U))
        {
            response[idx++] = (char)ch;
        }

        if (ch != '\n') { continue; }

        const char* line = &response[line_start];
        if (hc05_LineIsOK(line))           { return HC05_OK;    }
        // "ERROR:(x)" en el firmware original; "FAIL" en clones (comando no soportado o rechazado)
        if ((strstr(line, "ERROR") != NULL) || (strncmp(line, "FAIL", 4U) == 0)) { return HC05_ERROR; }
        line_start = idx;
    }

    return HC05_TIMEOUT;
}

/**
 * @brief Envía un comando de consulta y copia el valor que sigue a prefix (hasta "\r\n").
 *
 * @param command      Comando de consulta (p. ej. "AT+NAME?").
 * @param prefix       Prefijo de la respuesta sin separador (p. ej. "+NAME").
 * @param[out] value   Buffer de destino; solo se escribe si todo salió bien.
 * @param value_size   Tamaño de value.
 *
 * @return HC05_Status_t ERROR si falta el prefijo o el valor no cabe en value.
 */
static HC05_Status_t hc05_Query(const char* command, const char* prefix, char* value, size_t value_size)
{
    char response[HC05_BUFFER_SIZE];

    HC05_Status_t status = hc05_SendCommand(command, response, sizeof(response));
    if (status != HC05_OK) { return status; }

    // El separador tras el prefijo es ':' o '=' según el firmware ("+NAME:x", "+ADDR=x")
    const char* start = strstr(response, prefix);
    if (start == NULL) { return HC05_ERROR; }
    start += strlen(prefix);
    if ((*start != ':') && (*start != '=')) { return HC05_ERROR; }
    start++;

    size_t len = strcspn(start, "\r\n");
    if ((len >= 3U) && (strncmp(&start[len - 3U], " OK", 3U) == 0)) { len -= 3U; }  // OK en la misma línea
    if (len >= value_size) { return HC05_ERROR; }

    memcpy(value, start, len);
    value[len] = '\0';

    return HC05_OK;
}

/**
 * @brief Consulta un valor de un solo dígito entre 0 y max (AT+ROLE?, AT+CMODE?).
 *
 * @param[out] digit Valor leído; solo se escribe si todo salió bien.
 *
 * @return HC05_Status_t ERROR si la respuesta no es un dígito en rango.
 */
static HC05_Status_t hc05_QueryDigit(const char* command, const char* prefix, uint8_t max, uint8_t* digit)
{
    char value[8];

    HC05_Status_t status = hc05_Query(command, prefix, value, sizeof(value));
    if (status != HC05_OK) { return status; }

    if ((value[0] < '0') || (value[0] > (char)('0' + max)) || (value[1] != '\0')) { return HC05_ERROR; }

    *digit = (uint8_t)(value[0] - '0');

    return HC05_OK;
}

/**
 * @brief Valida el estado para un comando AT y lo envía descartando la respuesta.
 *
 * @return HC05_Status_t Estado de la operación.
 */
static HC05_Status_t hc05_Command(const char* command)
{
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    char response[HC05_BUFFER_SIZE];
    return hc05_SendCommand(command, response, sizeof(response));
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

/**
 * @brief Inicializa el módulo HC-05 en modo AT.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_Init(UART_HandleTypeDef* huart,
                        GPIO_TypeDef* En_GPIOx, uint16_t En_Pin,
                        GPIO_TypeDef* Power_GPIOx, uint16_t Power_Pin)
{
    // 1. Validar parámetros
    if (huart == NULL) { return HC05_INVALID_PARAM; }

    // 2. Re-Init: se ignora a propósito, solo puede devolver NOT_INITIALIZED
    if (HC05_Initialized)
    {
        (void)HC05_DeInit();
    }

    HC05_huart     = huart;
    HC05_EnPort    = En_GPIOx;
    HC05_EnPin     = En_Pin;
    HC05_PowerPort = Power_GPIOx;
    HC05_PowerPin  = Power_Pin;

    // 3. Arrancar el módulo con EN en alto para que entre en modo AT
    hc05_EnterATMode();   // No hace nada si EN no se controla

    if (hc05_HasPower())
    {
        hc05_PowerCycle(GPIO_PIN_SET);  // Arranca en modo AT; la UART se configura en el paso 4
    }
    else if ((HC05_EnPort != NULL) && (HC05_EnPin != 0U))
    {
        HAL_Delay(2000U);   // Tiempo para reconectar VCC a mano
    }

    HC05_ATMode = 1U;

    // 4. Probar "AT" con cada baudrate admitido. Por pasadas y no varios intentos por
    //    baudrate: si el módulo aún está arrancando, la segunda pasada lo encuentra
    // ponytail: hasta ~20 s si no hay módulo; ordenar HC05_Baudrates si importa
    HC05_Status_t status = HC05_TIMEOUT;

    for (uint8_t pass = 0U; pass < HC05_INIT_PASSES; pass++)
    {
        for (uint8_t b = 0U; b < HC05_BAUDRATE_COUNT; b++)
        {
            status = hc05_ConfigUART(HC05_Baudrates[b]);
            if (status != HC05_OK) { continue; }

            HAL_Delay(300U);
            char response[HC05_BUFFER_SIZE];
            status = hc05_SendCommand("AT", response, sizeof(response));
            if (status == HC05_OK)
            {
                // 5. Marcar como inicializado solo al final, tras un Init exitoso
                HC05_Initialized = 1U;
                return HC05_OK;
            }
        }
    }

    // 6. Fallo: no dejar EN en alto ni el módulo alimentado
    hc05_Release();
    return status;
}

/**
 * @brief Desinicializa el módulo HC-05.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_DeInit(void)
{
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    hc05_Release();

    return HC05_OK;
}

/**
 * @brief Verifica que el módulo responda a "AT".
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_Test(void)
{
    return hc05_Command("AT");
}

/**
 * @brief Reinicia el módulo (AT+RESET).
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_Reset(void)
{
    HC05_Status_t status = hc05_Command("AT+RESET");
    if (status != HC05_OK) { return status; }

    HAL_Delay(1000U);   // Esperar a que el módulo reinicie

    return HC05_OK;
}

/**
 * @brief Restaura la configuración de fábrica (AT+ORGL).
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_FactoryReset(void)
{
    HC05_Status_t status = hc05_Command("AT+ORGL");
    if (status != HC05_OK) { return status; }

    HAL_Delay(1000U);   // Esperar a que aplique la configuración de fábrica

    return HC05_OK;
}

/**
 * @brief Obtiene la dirección Bluetooth del módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetAddress(char* address)
{
    if (address == NULL)        { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    return hc05_Query("AT+ADDR?", "+ADDR", address, HC05_ADDR_SIZE);
}

/**
 * @brief Establece el nombre del módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetName(const char* name)
{
    if ((name == NULL) || (name[0] == '\0') || (strlen(name) > (HC05_NAME_SIZE - 1U)))
    {
        return HC05_INVALID_PARAM;
    }

    char command[HC05_BUFFER_SIZE];
    (void)snprintf(command, sizeof(command), "AT+NAME=%s", name);

    return hc05_Command(command);
}

/**
 * @brief Obtiene el nombre del módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetName(char* name)
{
    if (name == NULL)           { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    return hc05_Query("AT+NAME?", "+NAME", name, HC05_NAME_SIZE);
}

/**
 * @brief Configura el rol del módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetRole(HC05_Role_t role)
{
    if (role > HC05_ROLE_SLAVE_LOOP) { return HC05_INVALID_PARAM; }

    char command[HC05_BUFFER_SIZE];
    (void)snprintf(command, sizeof(command), "AT+ROLE=%u", (unsigned)role);

    return hc05_Command(command);
}

/**
 * @brief Obtiene el rol actual del módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetRole(HC05_Role_t* role)
{
    if (role == NULL)           { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    uint8_t value;
    HC05_Status_t status = hc05_QueryDigit("AT+ROLE?", "+ROLE", (uint8_t)HC05_ROLE_SLAVE_LOOP, &value);
    if (status != HC05_OK) { return status; }

    *role = (HC05_Role_t)value;

    return HC05_OK;
}

/**
 * @brief Establece el PIN de emparejamiento.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetPin(const char* pin)
{
    if ((pin == NULL) || (strlen(pin) != (HC05_PIN_SIZE - 1U))) { return HC05_INVALID_PARAM; }

    for (uint8_t i = 0U; i < (HC05_PIN_SIZE - 1U); i++)
    {
        if ((pin[i] < '0') || (pin[i] > '9')) { return HC05_INVALID_PARAM; }
    }

    char command[HC05_BUFFER_SIZE];

    // Formato estándar con comillas; algunos firmwares solo lo aceptan sin ellas
    (void)snprintf(command, sizeof(command), "AT+PSWD=\"%s\"", pin);
    HC05_Status_t status = hc05_Command(command);
    if (status != HC05_ERROR) { return status; }

    (void)snprintf(command, sizeof(command), "AT+PSWD=%s", pin);
    return hc05_Command(command);
}

/**
 * @brief Obtiene el PIN de emparejamiento.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetPin(char* pin)
{
    if (pin == NULL)            { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    char value[HC05_PIN_SIZE + 2U];     // Admite el PIN entre comillas
    HC05_Status_t status = hc05_Query("AT+PSWD?", "+PSWD", value, sizeof(value));
    if (status != HC05_OK) { return status; }

    const char* digits = (value[0] == '"') ? &value[1] : value;

    for (uint8_t i = 0U; i < (HC05_PIN_SIZE - 1U); i++)
    {
        if ((digits[i] < '0') || (digits[i] > '9')) { return HC05_ERROR; }
    }

    // Rechazar PINs de más de 4 dígitos en vez de devolverlos truncados
    char end = digits[HC05_PIN_SIZE - 1U];
    if ((end != '\0') && (end != '"')) { return HC05_ERROR; }

    memcpy(pin, digits, HC05_PIN_SIZE - 1U);
    pin[HC05_PIN_SIZE - 1U] = '\0';

    return HC05_OK;
}

/**
 * @brief Borra la lista de dispositivos emparejados.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_ClearPairedDevices(void)
{
    HC05_Status_t status = hc05_Command("AT+RMAAD");
    if (status != HC05_OK) { return status; }

    HAL_Delay(500U);

    return HC05_OK;
}

/**
 * @brief Configura el modo de conexión.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetConnectMode(HC05_ConnectMode_t mode)
{
    if (mode > HC05_CONNECT_MODE_SLAVE) { return HC05_INVALID_PARAM; }

    char command[HC05_BUFFER_SIZE];
    (void)snprintf(command, sizeof(command), "AT+CMODE=%u", (unsigned)mode);

    return hc05_Command(command);
}

/**
 * @brief Obtiene el modo de conexión actual.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetConnectMode(HC05_ConnectMode_t* mode)
{
    if (mode == NULL)           { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    uint8_t value;
    HC05_Status_t status = hc05_QueryDigit("AT+CMODE?", "+CMODE", (uint8_t)HC05_CONNECT_MODE_SLAVE, &value);
    if (status != HC05_OK) { return status; }

    *mode = (HC05_ConnectMode_t)value;

    return HC05_OK;
}

/**
 * @brief Establece la dirección fija a la que se conecta el módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetFixedAddressToConnect(const char* address)
{
    char bind[15];
    if ((address == NULL) || !hc05_FormatBindAddress(address, bind)) { return HC05_INVALID_PARAM; }

    char command[HC05_BUFFER_SIZE];
    (void)snprintf(command, sizeof(command), "AT+BIND=%s", bind);

    return hc05_Command(command);
}

/**
 * @brief Obtiene la dirección fija a la que se conecta el módulo.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetFixedAddressConnected(char* address)
{
    if (address == NULL)        { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    return hc05_Query("AT+BIND?", "+BIND", address, HC05_ADDR_SIZE);
}

/**
 * @brief Configura el baudrate del modo datos.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SetDataBaudrate(uint32_t baudrate)
{
    if (!hc05_IsValidBaudrate(baudrate)) { return HC05_INVALID_PARAM; }

    char command[HC05_BUFFER_SIZE];
    (void)snprintf(command, sizeof(command), "AT+UART=%lu,0,0", (unsigned long)baudrate);

    HC05_Status_t status = hc05_Command(command);
    if (status != HC05_OK) { return status; }

    // En el HC-05 original el modo AT sigue a 38400; algunos clones aplican AT+UART
    // al instante también en modo AT. Si ya no responde, se sigue al nuevo baudrate.
    char response[HC05_BUFFER_SIZE];
    if (hc05_SendCommand("AT", response, sizeof(response)) == HC05_OK) { return HC05_OK; }

    status = hc05_ConfigUART(baudrate);
    if (status != HC05_OK) { return status; }

    return hc05_SendCommand("AT", response, sizeof(response));
}

/**
 * @brief Obtiene el baudrate del modo datos.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_GetDataBaudrate(uint32_t* baudrate)
{
    if (baudrate == NULL)       { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }

    char value[24];     // "115200,0,0"
    HC05_Status_t status = hc05_Query("AT+UART?", "+UART", value, sizeof(value));
    if (status != HC05_OK) { return status; }

    char* end;
    unsigned long baud = strtoul(value, &end, 10);
    if ((end == value) || (*end != ',')) { return HC05_ERROR; }

    *baudrate = (uint32_t)baud;
    return HC05_OK;
}

/**
 * @brief Pasa el módulo a modo datos.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_EnterDataMode(uint32_t baudrate)
{
    if (!hc05_IsValidBaudrate(baudrate)) { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U)          { return HC05_NOT_INITIALIZED; }
    if (HC05_ATMode != 1U)               { return HC05_WRONG_MODE;      }

    // 1. EN en bajo ANTES del reinicio: el módulo arranca en modo datos sin carrera
    hc05_ExitATMode();

    // 2. Reiniciar el módulo. Con alimentación controlada se corta VCC: funciona con
    //    cualquier firmware (algunos clones aceptan AT+RESET pero no se reinician)
    if (hc05_HasPower())
    {
        hc05_PowerCycle(GPIO_PIN_RESET);
    }
    else
    {
        // Se envía directo (hc05_SendCommand exige modo AT) y se ignora la respuesta:
        // el módulo puede reiniciarse antes de que llegue el "OK"
        (void)hc05_Transmit((const uint8_t*)"AT+RESET\r\n", 10U, HC05_TIMEOUT_MS);
        HAL_Delay(1500U);   // Esperar el arranque en modo datos
    }

    // 3. Reconfigurar la UART del MCU al baudrate de datos (descarta lo del arranque)
    HC05_Status_t status = hc05_ConfigUART(baudrate);
    if (status != HC05_OK) { return status; }

    // 4. Desde aquí todo lo que llegue se guarda en el buffer circular por IT
    return hc05_StartRx();
}

/**
 * @brief Envía datos por Bluetooth.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_SendData(const uint8_t* data, uint16_t size)
{
    if ((data == NULL) || (size == 0U)) { return HC05_INVALID_PARAM;   }
    if (HC05_Initialized != 1U)         { return HC05_NOT_INITIALIZED; }
    if (HC05_ATMode != 0U)              { return HC05_WRONG_MODE;      }

    return hc05_Transmit(data, size, HC05_TIMEOUT_MS);
}

/**
 * @brief Recibe datos por Bluetooth.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_ReceiveData(uint8_t* data, uint16_t size, uint32_t timeout)
{
    // El buffer circular guarda como mucho HC05_RX_BUFFER_SIZE - 1 bytes
    if ((data == NULL) || (size == 0U) || (size >= HC05_RX_BUFFER_SIZE)) { return HC05_INVALID_PARAM; }
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }
    if (HC05_ATMode != 0U)      { return HC05_WRONG_MODE;      }

    uint32_t start = HAL_GetTick();

    while (hc05_RxCount() < size)
    {
        if ((HAL_GetTick() - start) >= timeout) { return HC05_TIMEOUT; }  // Lo recibido se queda en el buffer
    }

    hc05_RxRead(data, size);
    return HC05_OK;
}

/**
 * @brief Recibe un mensaje de longitud desconocida.
 *
 * @return HC05_Status_t Estado de la operación.
 */
HC05_Status_t HC05_ReceiveMessage(uint8_t* data, uint16_t size, uint16_t* len, uint32_t timeout)
{
    if ((data == NULL) || (len == NULL) || (size == 0U)) { return HC05_INVALID_PARAM; }
    *len = 0U;
    if (HC05_Initialized != 1U) { return HC05_NOT_INITIALIZED; }
    if (HC05_ATMode != 0U)      { return HC05_WRONG_MODE;      }

    // Lo más que puede juntar el buffer circular; si no, un flujo sin pausas nunca terminaría
    uint16_t full  = (size < HC05_RX_BUFFER_SIZE) ? size : (uint16_t)(HC05_RX_BUFFER_SIZE - 1U);
    uint32_t start = HAL_GetTick();

    for (;;)
    {
        // count antes que RxTick: si entra un byte entre ambas lecturas, el tick es
        // nuevo y el mensaje aún no se da por terminado
        uint16_t count = hc05_RxCount();

        // Mensaje completo: llena data o la línea lleva HC05_MSG_GAP_MS sin bytes nuevos.
        // El hueco (y no el IDLE de la USART) une los trozos en que el HC-05 parte el mensaje
        if ((count >= full) || ((count > 0U) && ((HAL_GetTick() - HC05_RxTick) >= HC05_MSG_GAP_MS)))
        {
            if (count > size) { count = size; }
            hc05_RxRead(data, count);
            *len = count;
            return HC05_OK;
        }

        // Un mensaje a medias se queda en el buffer para la siguiente llamada
        if ((HAL_GetTick() - start) >= timeout) { return HC05_TIMEOUT; }
    }
}

/**
 * @brief Guarda el byte recibido en el buffer circular y rearma la recepción.
 */
void HC05_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    if ((HC05_RxActive != 1U) || (huart != HC05_huart)) { return; }

    uint16_t next = (uint16_t)((HC05_RxHead + 1U) % HC05_RX_BUFFER_SIZE);

    // ponytail: con el buffer lleno se descartan los bytes nuevos sin aviso;
    // añadir un contador de perdidos si hace falta detectarlo
    if (next != HC05_RxTail)
    {
        HC05_RxBuffer[HC05_RxHead] = HC05_RxByte;
        HC05_RxHead = next;
    }
    HC05_RxTick = HAL_GetTick();

    (void)HAL_UART_Receive_IT(huart, &HC05_RxByte, 1U);
}

/**
 * @brief Rearma la recepción si la HAL la abortó por un error bloqueante (ORE).
 */
void HC05_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    if ((HC05_RxActive != 1U) || (huart != HC05_huart)) { return; }

    // Con ruido o framing la HAL sigue recibiendo (RxState en BUSY_RX): no se toca
    if (huart->RxState == HAL_UART_STATE_READY)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        (void)HAL_UART_Receive_IT(huart, &HC05_RxByte, 1U);
    }
}
