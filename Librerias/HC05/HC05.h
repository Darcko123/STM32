/**
 * @file HC05.h
 *
 * @brief Librería para el módulo Bluetooth HC-05 mediante UART en STM32.
 *
 * El módulo arranca en modo AT (comandos de configuración). Tras configurar,
 * HC05_EnterDataMode() lo pasa a modo datos (Bluetooth transparente). Para
 * volver a modo AT hay que llamar de nuevo a HC05_Init().
 *
 * En modo AT la UART se usa por polling. En modo datos la recepción es por
 * interrupción byte a byte hacia un buffer circular: requiere la interrupción
 * global de la UART habilitada en CubeMX (NVIC) y llamar a
 * HC05_UART_RxCpltCallback() / HC05_UART_ErrorCallback() desde
 * HAL_UART_RxCpltCallback() / HAL_UART_ErrorCallback().
 *
 * @author Daniel Ruiz
 * @date Diciembre 10, 2026
 * @version 2.0.0
 */

#ifndef HC05_H
#define HC05_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"
#include <stdint.h>

// ============================================================================
// MACROS Y CONSTANTES HC05
// ============================================================================

#ifndef HC05_TIMEOUT_MS
#define HC05_TIMEOUT_MS     2000U       /**< Timeout de transmisión UART en ms (redefinible antes de incluir) */
#endif

#ifndef HC05_RX_BUFFER_SIZE
#define HC05_RX_BUFFER_SIZE 256U        /**< Buffer circular de modo datos; guarda hasta SIZE-1 bytes (redefinible) */
#endif

#ifndef HC05_MSG_GAP_MS
#define HC05_MSG_GAP_MS     20U         /**< Pausa sin bytes que cierra un mensaje en HC05_ReceiveMessage (redefinible) */
#endif

#define HC05_BUFFER_SIZE    64U         /**< Tamaño de los buffers de comando y respuesta AT */
#define HC05_AT_BAUDRATE    38400U      /**< Baudrate del modo AT */
#define HC05_DATA_BAUDRATE  115200U     /**< Baudrate sugerido para el modo datos */

#define HC05_NAME_SIZE      21U         /**< Buffer mínimo para HC05_GetName (20 caracteres + '\0') */
#define HC05_PIN_SIZE       5U          /**< Buffer mínimo para HC05_GetPin (4 dígitos + '\0') */
#define HC05_ADDR_SIZE      21U         /**< Buffer mínimo para HC05_GetAddress y HC05_GetFixedAddressConnected */

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================

/**
 * @brief Enumeración para estados de retorno del HC05.
 */
typedef enum {
    HC05_OK              = 0,   /**< Operación exitosa */
    HC05_ERROR           = 1,   /**< Error en la operación o el módulo respondió ERROR */
    HC05_TIMEOUT         = 2,   /**< El módulo no respondió a tiempo */
    HC05_NOT_INITIALIZED = 3,   /**< Módulo no inicializado */
    HC05_INVALID_PARAM   = 4,   /**< Parámetro inválido */
    HC05_WRONG_MODE      = 5    /**< Función no disponible en el modo actual (AT / datos) */
} HC05_Status_t;

/**
 * @brief Rol del HC-05 (AT+ROLE).
 */
typedef enum {
    HC05_ROLE_SLAVE      = 0,   /**< Modo esclavo */
    HC05_ROLE_MASTER     = 1,   /**< Modo maestro */
    HC05_ROLE_SLAVE_LOOP = 2    /**< Modo esclavo en bucle */
} HC05_Role_t;

/**
 * @brief Modo de conexión del HC-05 (AT+CMODE).
 */
typedef enum {
    HC05_CONNECT_MODE_FIXED = 0,    /**< Conectar a la dirección fija (AT+BIND) */
    HC05_CONNECT_MODE_ANY   = 1,    /**< Conectar a cualquier dirección */
    HC05_CONNECT_MODE_SLAVE = 2     /**< Modo esclavo en bucle */
} HC05_ConnectMode_t;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Inicializa el módulo HC-05 en modo AT.
 *
 * Pone EN en alto, reinicia la alimentación (si hay pin de control) y busca el
 * módulo probando "AT" en todos los baudrates admitidos, empezando por 38400
 * (modo AT del HC-05 original; en clones el modo AT usa el baudrate de AT+UART). Si ya estaba inicializado, desinicializa primero. Si falla,
 * deja EN en bajo y apaga la alimentación (si se controla).
 *
 * @param huart       Handle de la UART ya inicializada por CubeMX.
 * @param En_GPIOx    Puerto del pin EN/KEY (NULL si no se controla).
 * @param En_Pin      Pin EN/KEY (0 si no se controla).
 * @param Power_GPIOx Puerto del pin de alimentación (NULL si no se controla).
 * @param Power_Pin   Pin de alimentación (0 si no se controla).
 *
 * @return HC05_OK si el módulo respondió en modo AT.
 * @return HC05_INVALID_PARAM si huart es NULL.
 * @return HC05_TIMEOUT si el módulo no respondió con ningún baudrate.
 * @return HC05_ERROR si falla la configuración de la UART o el módulo respondió ERROR.
 *
 * @note Sin pin de alimentación espera 2 s para reconectar VCC a mano con EN en alto.
 */
HC05_Status_t HC05_Init(UART_HandleTypeDef* huart,
                        GPIO_TypeDef* En_GPIOx, uint16_t En_Pin,
                        GPIO_TypeDef* Power_GPIOx, uint16_t Power_Pin);

/**
 * @brief Desinicializa el módulo: pone EN en bajo y apaga la alimentación si se controla.
 *
 * @return HC05_OK si se desinicializó correctamente.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 */
HC05_Status_t HC05_DeInit(void);

/**
 * @brief Verifica que el módulo responda a "AT".
 *
 * @return HC05_OK si respondió OK.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_Test(void);

/**
 * @brief Reinicia el módulo (AT+RESET) y espera 1 s.
 *
 * @return HC05_OK si el módulo aceptó el comando.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_Reset(void);

/**
 * @brief Restaura la configuración de fábrica (AT+ORGL) y espera 1 s.
 *
 * @return HC05_OK si el módulo aceptó el comando.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_FactoryReset(void);

/**
 * @brief Obtiene la dirección Bluetooth del módulo (AT+ADDR?).
 *
 * @param[out] address Buffer de al menos HC05_ADDR_SIZE bytes (p. ej. "98d3:31:fb1234").
 *
 * @return HC05_OK si se leyó la dirección.
 * @return HC05_INVALID_PARAM si address es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no es válida o no cabe en el buffer.
 */
HC05_Status_t HC05_GetAddress(char* address);

/**
 * @brief Establece el nombre del módulo (AT+NAME=).
 *
 * @param name Nombre de 1 a 20 caracteres.
 *
 * @return HC05_OK si el módulo aceptó el nombre.
 * @return HC05_INVALID_PARAM si name es NULL, vacío o mayor de 20 caracteres.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetName(const char* name);

/**
 * @brief Obtiene el nombre del módulo (AT+NAME?).
 *
 * @param[out] name Buffer de al menos HC05_NAME_SIZE bytes.
 *
 * @return HC05_OK si se leyó el nombre.
 * @return HC05_INVALID_PARAM si name es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no es válida o no cabe en el buffer.
 */
HC05_Status_t HC05_GetName(char* name);

/**
 * @brief Configura el rol del módulo (AT+ROLE=).
 *
 * @param role Rol a desempeñar (HC05_Role_t).
 *
 * @return HC05_OK si el módulo aceptó el rol.
 * @return HC05_INVALID_PARAM si role está fuera de rango.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetRole(HC05_Role_t role);

/**
 * @brief Obtiene el rol actual del módulo (AT+ROLE?).
 *
 * @param[out] role Puntero donde se guarda el rol.
 *
 * @return HC05_OK si se leyó el rol.
 * @return HC05_INVALID_PARAM si role es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no es válida.
 */
HC05_Status_t HC05_GetRole(HC05_Role_t* role);

/**
 * @brief Establece el PIN de emparejamiento (AT+PSWD=).
 *
 * Prueba primero con el PIN entre comillas y, si falla, sin comillas
 * (según el firmware del módulo).
 *
 * @param pin PIN de 4 dígitos.
 *
 * @return HC05_OK si el módulo aceptó el PIN.
 * @return HC05_INVALID_PARAM si pin es NULL o no son 4 dígitos.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetPin(const char* pin);

/**
 * @brief Obtiene el PIN de emparejamiento (AT+PSWD?).
 *
 * @param[out] pin Buffer de al menos HC05_PIN_SIZE bytes.
 *
 * @return HC05_OK si se leyó el PIN.
 * @return HC05_INVALID_PARAM si pin es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no contiene 4 dígitos.
 */
HC05_Status_t HC05_GetPin(char* pin);

/**
 * @brief Borra la lista de dispositivos emparejados (AT+RMAAD).
 *
 * @return HC05_OK si el módulo aceptó el comando.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_ClearPairedDevices(void);

/**
 * @brief Configura el modo de conexión (AT+CMODE=).
 *
 * @param mode Modo de conexión (HC05_ConnectMode_t).
 *
 * @return HC05_OK si el módulo aceptó el modo.
 * @return HC05_INVALID_PARAM si mode está fuera de rango.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetConnectMode(HC05_ConnectMode_t mode);

/**
 * @brief Obtiene el modo de conexión actual (AT+CMODE?).
 *
 * @param[out] mode Puntero donde se guarda el modo.
 *
 * @return HC05_OK si se leyó el modo.
 * @return HC05_INVALID_PARAM si mode es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no es válida.
 */
HC05_Status_t HC05_GetConnectMode(HC05_ConnectMode_t* mode);

/**
 * @brief Establece la dirección fija a la que se conecta el módulo (AT+BIND=).
 *
 * @param address Dirección Bluetooth "NAP:UAP:LAP" o "NAP,UAP,LAP" en hexadecimal
 *                (p. ej. "98d3:31:fb1234", tal como la devuelve HC05_GetAddress).
 *
 * @return HC05_OK si el módulo aceptó la dirección.
 * @return HC05_INVALID_PARAM si address es NULL o no tiene 3 campos hex de hasta 4, 2 y 6 dígitos.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetFixedAddressToConnect(const char* address);

/**
 * @brief Obtiene la dirección fija a la que se conecta el módulo (AT+BIND?).
 *
 * @param[out] address Buffer de al menos HC05_ADDR_SIZE bytes.
 *
 * @return HC05_OK si se leyó la dirección.
 * @return HC05_INVALID_PARAM si address es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si la respuesta no es válida o no cabe en el buffer.
 */
HC05_Status_t HC05_GetFixedAddressConnected(char* address);

/**
 * @brief Configura el baudrate del modo datos (AT+UART=baud,0,0).
 *
 * En clones que aplican el cambio al instante también en modo AT, reconfigura la
 * UART del MCU al nuevo baudrate para seguir enviando comandos.
 *
 * @param baudrate 1200, 2400, 4800, 9600, 19200, 38400, 57600 o 115200.
 *
 * @return HC05_OK si el módulo aceptó el baudrate.
 * @return HC05_INVALID_PARAM si baudrate no es uno de los admitidos.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo ni a la velocidad anterior ni a la nueva.
 * @return HC05_ERROR si el módulo respondió ERROR o falló la UART.
 */
HC05_Status_t HC05_SetDataBaudrate(uint32_t baudrate);

/**
 * @brief Obtiene el baudrate del modo datos guardado en el módulo (AT+UART?).
 *
 * @param[out] baudrate Baudrate leído.
 *
 * @return HC05_OK si se leyó el baudrate.
 * @return HC05_INVALID_PARAM si baudrate es NULL.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo datos.
 * @return HC05_TIMEOUT si el módulo no respondió a tiempo.
 * @return HC05_ERROR si el módulo respondió ERROR o la respuesta no es "baud,stop,paridad".
 */
HC05_Status_t HC05_GetDataBaudrate(uint32_t* baudrate);

/**
 * @brief Pasa el módulo a modo datos (comunicación Bluetooth normal).
 *
 * Pone EN en bajo y reinicia el módulo para que arranque en modo datos: corta la
 * alimentación si se controla (pin Power de HC05_Init) o, si no, envía AT+RESET.
 * Después reconfigura la UART del MCU al baudrate indicado y arma la recepción
 * por interrupción hacia el buffer circular (vacío).
 *
 * @param baudrate Baudrate del modo datos (el configurado con HC05_SetDataBaudrate).
 *
 * @return HC05_OK si la UART quedó configurada en modo datos.
 * @return HC05_INVALID_PARAM si baudrate no es uno de los admitidos.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo ya está en modo datos.
 * @return HC05_TIMEOUT si la UART no respondió a tiempo al reconfigurarla.
 * @return HC05_ERROR si falla la reconfiguración de la UART o no se pudo armar la recepción por IT.
 */
HC05_Status_t HC05_EnterDataMode(uint32_t baudrate);

/**
 * @brief Envía datos por Bluetooth (solo en modo datos).
 *
 * @param data Datos a enviar.
 * @param size Cantidad de bytes.
 *
 * @return HC05_OK si se enviaron los datos.
 * @return HC05_INVALID_PARAM si data es NULL o size es 0.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo AT.
 * @return HC05_TIMEOUT si la UART no terminó en HC05_TIMEOUT_MS.
 * @return HC05_ERROR para cualquier otro fallo del HAL.
 */
HC05_Status_t HC05_SendData(const uint8_t* data, uint16_t size);

/**
 * @brief Lee exactamente size bytes del buffer circular (solo en modo datos).
 *
 * Espera hasta timeout ms a que haya size bytes. Si no llegan, no consume nada:
 * lo recibido sigue en el buffer para la siguiente llamada.
 *
 * @param[out] data    Buffer de destino.
 * @param size         Cantidad exacta de bytes a leer (1 a HC05_RX_BUFFER_SIZE - 1).
 * @param timeout      Timeout en ms (0 = no bloquea).
 *
 * @return HC05_OK si se leyeron size bytes.
 * @return HC05_INVALID_PARAM si data es NULL, size es 0 o size >= HC05_RX_BUFFER_SIZE.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo AT.
 * @return HC05_TIMEOUT si no había size bytes en timeout ms.
 */
HC05_Status_t HC05_ReceiveData(uint8_t* data, uint16_t size, uint32_t timeout);

/**
 * @brief Lee un mensaje de longitud desconocida del buffer circular (solo en modo datos).
 *
 * Un mensaje termina cuando la línea lleva HC05_MSG_GAP_MS sin bytes nuevos o
 * cuando llenaría data. La pausa une los trozos en que el HC-05 entrega un
 * mensaje largo. Si el mensaje no se completa en timeout ms, se queda en el
 * buffer y lo entrega una llamada posterior: con timeout 0 se puede consultar
 * en cada vuelta del bucle principal sin bloquearlo.
 *
 * @param[out] data    Buffer de destino.
 * @param size         Tamaño de data.
 * @param[out] len     Bytes leídos (0 si no hay mensaje completo).
 * @param timeout      Timeout en ms (0 = no bloquea).
 *
 * @return HC05_OK si se leyó un mensaje (al menos un byte).
 * @return HC05_INVALID_PARAM si data o len es NULL o size es 0.
 * @return HC05_NOT_INITIALIZED si el módulo no está inicializado.
 * @return HC05_WRONG_MODE si el módulo está en modo AT.
 * @return HC05_TIMEOUT si no hubo un mensaje completo en timeout ms.
 */
HC05_Status_t HC05_ReceiveMessage(uint8_t* data, uint16_t size, uint16_t* len, uint32_t timeout);

/**
 * @brief Manejador de recepción UART completa: llamar desde HAL_UART_RxCpltCallback.
 *
 * Guarda el byte en el buffer circular y rearma la recepción. Ignora otras UART
 * y no hace nada fuera del modo datos.
 *
 * @param huart Handle UART que pasa la HAL al callback.
 */
void HC05_UART_RxCpltCallback(UART_HandleTypeDef* huart);

/**
 * @brief Manejador de errores UART: llamar desde HAL_UART_ErrorCallback.
 *
 * Un overrun (ORE) hace que la HAL aborte la recepción por IT; esta función la
 * rearma. Con errores no bloqueantes (ruido, framing) la HAL sigue recibiendo.
 *
 * @param huart Handle UART que pasa la HAL al callback.
 */
void HC05_UART_ErrorCallback(UART_HandleTypeDef* huart);

#ifdef __cplusplus
}
#endif

#endif /* HC05_H */
