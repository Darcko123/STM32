# Librería para el módulo Bluetooth HC-05 en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![Version](https://img.shields.io/badge/Version-2.0.0-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/HC05)
[![Protocol](https://img.shields.io/badge/Protocol-UART-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/HC05)

---

## Tabla de Contenidos
- [Librería para el módulo Bluetooth HC-05 en STM32](#librería-para-el-módulo-bluetooth-hc-05-en-stm32)
  - [Tabla de Contenidos](#tabla-de-contenidos)
  - [Descripción](#descripción)
  - [Características](#características)
  - [Pinout y Conexiones](#pinout-y-conexiones)
    - [Pines requeridos](#pines-requeridos)
    - [Control de alimentación (`HC_Power`)](#control-de-alimentación-hc_power)
  - [Configuración UART](#configuración-uart)
  - [Configuración GPIO](#configuración-gpio)
    - [EN/KEY (`HC_EN`)](#enkey-hc_en)
    - [Alimentación (`HC_Power`)](#alimentación-hc_power)
  - [Configuración del Driver](#configuración-del-driver)
  - [Instalación](#instalación)
  - [Uso Básico](#uso-básico)
    - [1. Inicialización](#1-inicialización)
    - [2. Integrar los Callbacks UART](#2-integrar-los-callbacks-uart)
    - [3. Configurar el Módulo (modo AT)](#3-configurar-el-módulo-modo-at)
    - [4. Pasar a Modo Datos](#4-pasar-a-modo-datos)
    - [5. Enviar y Recibir Datos](#5-enviar-y-recibir-datos)
    - [6. Volver a Modo AT o Desinicializar](#6-volver-a-modo-at-o-desinicializar)
  - [API Reference](#api-reference)
    - [1. Tipos de Datos](#1-tipos-de-datos)
      - [`HC05_Status_t` - Estados de Retorno](#hc05_status_t---estados-de-retorno)
      - [`HC05_Role_t` - Rol del Módulo](#hc05_role_t---rol-del-módulo)
      - [`HC05_ConnectMode_t` - Modo de Conexión](#hc05_connectmode_t---modo-de-conexión)
    - [2. Funciones Públicas](#2-funciones-públicas)
      - [`HC05_Init()` - Inicialización del Driver](#hc05_init---inicialización-del-driver)
      - [`HC05_DeInit()` - Desinicialización del Driver](#hc05_deinit---desinicialización-del-driver)
      - [`HC05_Test()` - Prueba de Comunicación](#hc05_test---prueba-de-comunicación)
      - [`HC05_Reset()` / `HC05_FactoryReset()` - Reinicio](#hc05_reset--hc05_factoryreset---reinicio)
      - [`HC05_GetAddress()` - Dirección Bluetooth](#hc05_getaddress---dirección-bluetooth)
      - [`HC05_SetName()` / `HC05_GetName()` - Nombre](#hc05_setname--hc05_getname---nombre)
      - [`HC05_SetRole()` / `HC05_GetRole()` - Rol](#hc05_setrole--hc05_getrole---rol)
      - [`HC05_SetPin()` / `HC05_GetPin()` - PIN de Emparejamiento](#hc05_setpin--hc05_getpin---pin-de-emparejamiento)
      - [`HC05_ClearPairedDevices()` - Borrar Emparejamientos](#hc05_clearpaireddevices---borrar-emparejamientos)
      - [`HC05_SetConnectMode()` / `HC05_GetConnectMode()` - Modo de Conexión](#hc05_setconnectmode--hc05_getconnectmode---modo-de-conexión)
      - [`HC05_SetFixedAddressToConnect()` / `HC05_GetFixedAddressConnected()` - Dirección Fija](#hc05_setfixedaddresstoconnect--hc05_getfixedaddressconnected---dirección-fija)
      - [`HC05_SetDataBaudrate()` / `HC05_GetDataBaudrate()` - Baudrate de Datos](#hc05_setdatabaudrate--hc05_getdatabaudrate---baudrate-de-datos)
      - [`HC05_EnterDataMode()` - Paso a Modo Datos](#hc05_enterdatamode---paso-a-modo-datos)
      - [`HC05_SendData()` - Envío de Datos](#hc05_senddata---envío-de-datos)
      - [`HC05_ReceiveData()` - Recepción de Longitud Fija](#hc05_receivedata---recepción-de-longitud-fija)
      - [`HC05_ReceiveMessage()` - Recepción de Mensajes](#hc05_receivemessage---recepción-de-mensajes)
      - [`HC05_UART_RxCpltCallback()` - Callback de Recepción UART](#hc05_uart_rxcpltcallback---callback-de-recepción-uart)
      - [`HC05_UART_ErrorCallback()` - Callback de Error UART](#hc05_uart_errorcallback---callback-de-error-uart)
  - [Licencia](#licencia)
  - [Changelog](#changelog)
    - [\[Unreleased\]](#unreleased)
      - [Added](#added)
      - [Changed](#changed)
      - [Fixed](#fixed)

---

## Descripción

Librería desarrollada en C para controlar el módulo Bluetooth **HC-05** (y clones como el ZS-040) desde microcontroladores STM32 mediante UART y HAL. Permite configurar el módulo con comandos AT (nombre, PIN, rol, modo de conexión, baudrate...) y después pasarlo a **modo datos** para usarlo como puerto serie Bluetooth transparente.

El módulo funciona en dos modos que la librería gestiona por ti:

- **Modo AT**: se entra al arrancar el módulo con EN/KEY en alto. La UART se usa por polling.
- **Modo datos**: se entra con `HC05_EnterDataMode()`. La recepción es por interrupción hacia un buffer circular.

Ideal para telemetría inalámbrica, control remoto desde el teléfono y enlaces serie entre dos placas.

---

## Características

- **Configuración completa por AT**: nombre, PIN, rol, modo de conexión, dirección fija (`AT+BIND`), baudrate de datos, reinicio y restauración de fábrica.
- **Detección automática del baudrate**: `HC05_Init()` prueba `AT` en todos los baudrates admitidos (38400 primero), así que funciona aunque el módulo se haya configurado antes a otra velocidad.
- **Control opcional de EN/KEY y de la alimentación**: la librería reinicia el módulo en el modo correcto sin intervención manual. Sin esos pines, también funciona.
- **Recepción por interrupción en modo datos**: buffer circular de `HC05_RX_BUFFER_SIZE` bytes; no se pierden bytes mientras el programa hace otra cosa. Sin DMA.
- **Lectura de mensajes de longitud desconocida**: `HC05_ReceiveMessage()` cierra un mensaje tras `HC05_MSG_GAP_MS` sin bytes nuevos y no bloquea con `timeout = 0`.
- **Compatibilidad con clones**: prueba los dos formatos de `AT+PSWD` y sigue al módulo si aplica `AT+UART` al instante también en modo AT.
- **Protección de modo**: las funciones AT devuelven `HC05_WRONG_MODE` en modo datos y viceversa.
- **Recuperación tras overrun**: `HC05_UART_ErrorCallback()` rearma la recepción si la HAL la aborta por un ORE.
- **Portabilidad**: incluye `main.h`, así que funciona con cualquier familia STM32 generada por CubeMX.
- **Instancia única**: el driver gestiona un único módulo HC-05 por proyecto.

---

## Pinout y Conexiones

### Pines requeridos

La placa típica del HC-05 (ZS-040 y similares) expone 6 pines:

| Pin HC-05 | Conectar a | Observaciones |
|-----------|------------|---------------|
| **VCC** | 5 V (directo o a través del interruptor de `HC_Power`) | La placa tiene regulador a 3.3 V; admite unos 3.6–6 V |
| **GND** | GND del STM32 | Masa común obligatoria |
| **TXD** | `UART_RX` del STM32 (PA3) | Salida de 3.3 V, compatible directo |
| **RXD** | `UART_TX` del STM32 (PA2) | Entrada de 3.3 V: con el STM32 no hace falta divisor resistivo |
| **EN / KEY** | `HC_EN` (PB10) o sin conectar | Alto al arrancar = modo AT; bajo = modo datos |
| **STATE** | Sin conectar | La librería no lo usa |

> [!NOTE]
> TX y RX van **cruzados**: el TX del STM32 va al RXD del módulo y viceversa.

> [!TIP]
> En algunas placas el pin EN no llega al KEY del módulo. Si `HC05_Init()` devuelve `HC05_TIMEOUT` aunque EN está en alto, mantén pulsado el botón de la placa mientras el módulo se enciende.

### Control de alimentación (`HC_Power`)

Un pin GPIO no puede alimentar el HC-05: el módulo consume decenas de mA al emparejar, y un pin del STM32 entrega como mucho ~25 mA. `HC_Power` debe controlar un **interruptor en el lado de VCC** (high-side) que se cierre con nivel alto, porque la librería usa `GPIO_PIN_SET` = encendido.

Montaje recomendado: un MOSFET de canal P conmuta los 5 V, y un NPN controla su compuerta desde el STM32:

![Esquemático del control de alimentación del HC-05](docs/hc05_power.png)

El esquemático fuente está en [docs/hc05_power.kicad_sch](docs/hc05_power.kicad_sch) (KiCad 9 o superior).

| Nivel en PB13 | Q1 (NPN) | Compuerta de Q2 | Q2 (P-MOSFET) | HC-05 |
|---------------|----------|-----------------|---------------|-------|
| Alto (`SET`) | Conduce | 0 V | Conduce | Encendido |
| Bajo (`RESET`) | Corte | 5 V (por R2) | Corte | Apagado |

- **R1 (1 kΩ)**: limita la corriente de base de Q1.
- **R2 (10 kΩ)**: mantiene Q2 apagado mientras el STM32 arranca o el pin está en alta impedancia.

> [!IMPORTANT]
> Evita conmutar el **GND** del módulo con un solo NPN o MOSFET de canal N (low-side). Con la masa abierta, el módulo puede alimentarse a medias a través de los pines TXD/RXD y no reiniciarse bien, y `HC05_Init()` necesita ese reinicio para entrar en modo AT.
>
> Con el interruptor en VCC puede pasar algo parecido, aunque en menor medida, por el TX del STM32 (en reposo está en alto). Si el módulo no entra en modo AT de forma fiable, añade una resistencia de 1 kΩ en serie entre PA2 y RXD.

Si no necesitas reiniciar el módulo desde el firmware, conecta VCC directo a 5 V y pasa `NULL, 0` como pin de alimentación (ver [Configuración GPIO](#configuración-gpio)).

---

## Configuración UART

La librería solo necesita una UART y, de forma opcional, dos salidas GPIO. El ejemplo de referencia ([HC05_Example](../../ExamplesLibraries/HC05_Example/)) usa una Black Pill (STM32F411CEU6) con esta asignación:

| Señal | Pin (ejemplo) | Periférico / Modo | User Label | ¿Obligatoria? |
|-------|---------------|-------------------|------------|---------------|
| UART TX → RXD del HC-05 | PA2 | `USART2_TX` | — | Sí |
| UART RX ← TXD del HC-05 | PA3 | `USART2_RX` | — | Sí |
| EN/KEY | PB10 | `GPIO_Output` | `HC_EN` | No |
| Alimentación | PB13 | `GPIO_Output` | `HC_Power` | No |

Configura el periférico en CubeMX (**Connectivity → USARTx**):

| Parámetro | Valor | Notas |
|-----------|-------|-------|
| **Mode** | Asynchronous | — |
| **Hardware Flow Control (RS232)** | Disable | El HC-05 no usa RTS/CTS |
| **Baud Rate** | Cualquiera (p. ej. 115200) | `HC05_Init()` busca el módulo en todos los baudrates admitidos, y `HC05_EnterDataMode()` reconfigura la UART al baudrate de datos |
| **Word Length** | 8 Bits | — |
| **Parity** | None | 8N1 |
| **Stop Bits** | 1 | — |
| **Data Direction** | Receive and Transmit | — |
| **Over Sampling** | 16 Samples | — |
| **USARTx global interrupt** | Enabled | **Requerido** para la recepción en modo datos |

> [!IMPORTANT]
> Habilita **USARTx global interrupt** en la pestaña **NVIC Settings**. Los comandos AT usan la UART por polling, pero en modo datos la recepción es por interrupción, byte a byte, hacia el buffer circular. Sin la interrupción, `HC05_ReceiveData()` y `HC05_ReceiveMessage()` nunca reciben nada.

---

## Configuración GPIO

### EN/KEY (`HC_EN`)

| Parámetro | Valor |
|-----------|-------|
| **GPIO mode** | Output Push Pull |
| **GPIO output level** | Low |
| **GPIO Pull-up/Pull-down** | No pull-up and no pull-down |
| **Maximum output speed** | Low |
| **User Label** | `HC_EN` |

Con EN en alto al arrancar, el módulo entra en modo AT; con EN en bajo, en modo datos. Dejarlo en **Low** por defecto evita que el módulo arranque en modo AT sin que la librería lo pida.

### Alimentación (`HC_Power`)

Misma configuración que EN/KEY, con User Label `HC_Power`. La librería lo trata como **activo en alto** (`GPIO_PIN_SET` = módulo encendido).

> [!WARNING]
> No alimentes el HC-05 directamente desde un pin GPIO. Usa el interruptor descrito en [Control de alimentación](#control-de-alimentación-hc_power).

Si no controlas la alimentación, pasa `NULL, 0` en esos parámetros: `HC05_Init()` espera 2 s para que reconectes VCC a mano con EN en alto. Si tampoco controlas EN, pasa `NULL, 0` también y pon el módulo en modo AT manualmente (botón del módulo o EN a 3.3 V al encenderlo).

Con las User Labels anteriores, CubeMX genera en `main.h` las macros `HC_EN_Pin`, `HC_EN_GPIO_Port`, `HC_Power_Pin` y `HC_Power_GPIO_Port`, que se pasan directamente a `HC05_Init()`.

---

## Configuración del Driver

Estas macros de `HC05.h` se pueden redefinir antes de incluir el `.h` o con `-D`:

| Macro | Valor por defecto | Descripción |
|-------|-------------------|-------------|
| `HC05_TIMEOUT_MS` | 2000 | Timeout de las transmisiones UART en ms |
| `HC05_RX_BUFFER_SIZE` | 256 | Tamaño del buffer circular de modo datos; guarda hasta `SIZE - 1` bytes |
| `HC05_MSG_GAP_MS` | 20 | Pausa sin bytes nuevos que cierra un mensaje en `HC05_ReceiveMessage()` |

Constantes fijas útiles para dimensionar buffers:

| Macro | Valor | Uso |
|-------|-------|-----|
| `HC05_NAME_SIZE` | 21 | Buffer mínimo para `HC05_GetName()` |
| `HC05_PIN_SIZE` | 5 | Buffer mínimo para `HC05_GetPin()` |
| `HC05_ADDR_SIZE` | 21 | Buffer mínimo para `HC05_GetAddress()` y `HC05_GetFixedAddressConnected()` |
| `HC05_AT_BAUDRATE` | 38400 | Baudrate del modo AT del HC-05 original |
| `HC05_DATA_BAUDRATE` | 115200 | Baudrate sugerido para el modo datos |

---

## Instalación

1. Copia `HC05.c` y `HC05.h` a tu proyecto (ej: `Librerias/HC05/`).
2. Incluye la librería en tu `main.c` o archivo principal:
   ```c
   #include "HC05.h"
   ```
3. Configura UART y GPIOs en CubeMX (ver secciones anteriores).
4. Genera código y compila.

---

## Uso Básico

### 1. Inicialización

```c
// En main(), después de MX_GPIO_Init() y MX_USART2_UART_Init()
if (HC05_Init(&huart2, HC_EN_GPIO_Port, HC_EN_Pin,
              HC_Power_GPIO_Port, HC_Power_Pin) != HC05_OK)
{
    Error_Handler();  // HC05_TIMEOUT: el módulo no respondió en modo AT
}
```

> [!IMPORTANT]
> `MX_GPIO_Init()` y `MX_USARTx_UART_Init()` deben ejecutarse **antes** de `HC05_Init()`: la librería recibe el handle de la UART ya inicializado.

### 2. Integrar los Callbacks UART

Dentro del bloque `/* USER CODE BEGIN 4 */` en `main.c`, implementa:

```c
/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    HC05_UART_RxCpltCallback(huart);
}

/* Un overrun (ORE) aborta la recepción por IT: la librería la rearma */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    HC05_UART_ErrorCallback(huart);
}
/* USER CODE END 4 */
```

> [!IMPORTANT]
> Ambas llamadas son **obligatorias** para el modo datos. Sin `HC05_UART_RxCpltCallback()` el buffer circular nunca recibe bytes; sin `HC05_UART_ErrorCallback()`, el primer overrun detiene la recepción para siempre.

### 3. Configurar el Módulo (modo AT)

```c
char addr[HC05_ADDR_SIZE];

HC05_SetName("MiHC05");
HC05_SetPin("1234");
HC05_SetRole(HC05_ROLE_SLAVE);
HC05_SetDataBaudrate(115200);
HC05_GetAddress(addr);              // ej. "98d3:31:fb1234"
```

> [!NOTE]
> Algunos clones rechazan ciertos comandos (p. ej. `AT+PSWD=` o `AT+CMODE=`) respondiendo `FAIL`: la función devuelve `HC05_ERROR` y la configuración anterior se mantiene.

### 4. Pasar a Modo Datos

```c
if (HC05_EnterDataMode(115200) != HC05_OK)
{
    Error_Handler();
}
```

El módulo se reinicia con EN en bajo y la UART del MCU pasa al baudrate indicado. A partir de aquí, las funciones AT devuelven `HC05_WRONG_MODE`.

### 5. Enviar y Recibir Datos

```c
uint8_t  msg[64];
uint16_t len;

// En el bucle principal: timeout 0, no bloquea
if (HC05_ReceiveMessage(msg, sizeof(msg), &len, 0) == HC05_OK)
{
    HC05_SendData(msg, len);   // Eco
}
```

Para leer un número exacto de bytes (p. ej. una trama binaria de tamaño fijo), usa `HC05_ReceiveData()`.

### 6. Volver a Modo AT o Desinicializar

```c
// Volver a modo AT: basta con inicializar de nuevo
HC05_Init(&huart2, HC_EN_GPIO_Port, HC_EN_Pin, HC_Power_GPIO_Port, HC_Power_Pin);

// O liberar el módulo: EN en bajo y alimentación apagada (si se controla)
HC05_DeInit();
```

---

## API Reference

### 1. Tipos de Datos

#### `HC05_Status_t` - Estados de Retorno

Enumeración que define todos los códigos de retorno posibles de la librería.

```c
typedef enum {
    HC05_OK              = 0,   /**< Operación exitosa */
    HC05_ERROR           = 1,   /**< Error en la operación o el módulo respondió ERROR */
    HC05_TIMEOUT         = 2,   /**< El módulo no respondió a tiempo */
    HC05_NOT_INITIALIZED = 3,   /**< Módulo no inicializado */
    HC05_INVALID_PARAM   = 4,   /**< Parámetro inválido */
    HC05_WRONG_MODE      = 5    /**< Función no disponible en el modo actual (AT / datos) */
} HC05_Status_t;
```

| Valor | Código | Significado |
|-------|--------|-------------|
| `HC05_OK` | 0 | Operación completada sin errores |
| `HC05_ERROR` | 1 | El módulo respondió `ERROR`/`FAIL`, la respuesta no es válida o falló la HAL |
| `HC05_TIMEOUT` | 2 | El módulo no respondió a tiempo, o no hay datos suficientes en el buffer |
| `HC05_NOT_INITIALIZED` | 3 | `HC05_Init()` no se llamó o falló |
| `HC05_INVALID_PARAM` | 4 | Parámetro nulo o fuera de rango |
| `HC05_WRONG_MODE` | 5 | Función AT llamada en modo datos, o función de datos llamada en modo AT |

> [!NOTE]
> Todas las funciones de modo AT (de `HC05_Test()` a `HC05_GetDataBaudrate()`) pueden devolver además `HC05_NOT_INITIALIZED`, `HC05_WRONG_MODE`, `HC05_TIMEOUT` y `HC05_ERROR`. Abajo solo se listan los retornos propios de cada función.

---

#### `HC05_Role_t` - Rol del Módulo

```c
typedef enum {
    HC05_ROLE_SLAVE      = 0,   /**< Modo esclavo */
    HC05_ROLE_MASTER     = 1,   /**< Modo maestro */
    HC05_ROLE_SLAVE_LOOP = 2    /**< Modo esclavo en bucle */
} HC05_Role_t;
```

| Valor | Descripción |
|-------|-------------|
| `HC05_ROLE_SLAVE` | Espera a que otro dispositivo (p. ej. un teléfono) se conecte. Valor de fábrica |
| `HC05_ROLE_MASTER` | Inicia la conexión con otro módulo (ver `HC05_SetConnectMode()`) |
| `HC05_ROLE_SLAVE_LOOP` | Esclavo que devuelve lo que recibe (bucle de prueba) |

---

#### `HC05_ConnectMode_t` - Modo de Conexión

```c
typedef enum {
    HC05_CONNECT_MODE_FIXED = 0,    /**< Conectar a la dirección fija (AT+BIND) */
    HC05_CONNECT_MODE_ANY   = 1,    /**< Conectar a cualquier dirección */
    HC05_CONNECT_MODE_SLAVE = 2     /**< Modo esclavo en bucle */
} HC05_ConnectMode_t;
```

| Valor | Descripción |
|-------|-------------|
| `HC05_CONNECT_MODE_FIXED` | Solo se conecta a la dirección fijada con `HC05_SetFixedAddressToConnect()` |
| `HC05_CONNECT_MODE_ANY` | Se conecta a cualquier dispositivo |
| `HC05_CONNECT_MODE_SLAVE` | Modo esclavo en bucle |

---

### 2. Funciones Públicas

#### `HC05_Init()` - Inicialización del Driver

Inicializa el driver y deja el módulo en **modo AT**. Todas las demás funciones retornan `HC05_NOT_INITIALIZED` si esta no se ha llamado con éxito.

```c
HC05_Status_t HC05_Init(UART_HandleTypeDef* huart,
                        GPIO_TypeDef* En_GPIOx, uint16_t En_Pin,
                        GPIO_TypeDef* Power_GPIOx, uint16_t Power_Pin);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `huart` | `UART_HandleTypeDef*` | Handle de la UART ya inicializada por CubeMX |
| `En_GPIOx` | `GPIO_TypeDef*` | Puerto del pin EN/KEY (`NULL` si no se controla) |
| `En_Pin` | `uint16_t` | Pin EN/KEY (`0` si no se controla) |
| `Power_GPIOx` | `GPIO_TypeDef*` | Puerto del pin de alimentación (`NULL` si no se controla) |
| `Power_Pin` | `uint16_t` | Pin de alimentación (`0` si no se controla) |

**Retorna**: `HC05_OK` si el módulo respondió en modo AT, `HC05_INVALID_PARAM` si `huart` es NULL, `HC05_TIMEOUT` si no respondió con ningún baudrate, `HC05_ERROR` si falla la configuración de la UART o el módulo respondió `ERROR`.

Llamarla de nuevo sin `HC05_DeInit()` es válido: desinicializa primero. Es la forma de volver a modo AT desde modo datos.

**Secuencia interna:**

1. Validación de `huart` y desinicialización previa, si la hay.
2. EN en alto (si se controla).
3. Reinicio del módulo: corte de alimentación de 0.5 s y 1.5 s de arranque (si se controla), o espera de 2 s para reconectar VCC a mano.
4. Prueba de `AT` con cada baudrate admitido (38400, 9600, 115200, 57600, 19200, 4800, 2400, 1200), en varias pasadas.
5. Si falla: EN en bajo y alimentación apagada.

> [!NOTE]
> Sin módulo conectado, la búsqueda de baudrate puede tardar hasta ~20 s antes de devolver `HC05_TIMEOUT`.

---

#### `HC05_DeInit()` - Desinicialización del Driver

Detiene la recepción por interrupción, pone EN en bajo y apaga la alimentación (si se controla).

```c
HC05_Status_t HC05_DeInit(void);
```

**Retorna**: `HC05_OK` si se desinicializó, `HC05_NOT_INITIALIZED` si el driver no estaba inicializado.

---

#### `HC05_Test()` - Prueba de Comunicación

Envía `AT` y comprueba que el módulo responde `OK`.

```c
HC05_Status_t HC05_Test(void);
```

**Retorna**: `HC05_OK` si respondió `OK`.

---

#### `HC05_Reset()` / `HC05_FactoryReset()` - Reinicio

`HC05_Reset()` envía `AT+RESET`; `HC05_FactoryReset()` envía `AT+ORGL` (configuración de fábrica). Ambas esperan 1 s tras la respuesta.

```c
HC05_Status_t HC05_Reset(void);
HC05_Status_t HC05_FactoryReset(void);
```

**Retorna**: `HC05_OK` si el módulo aceptó el comando.

> [!WARNING]
> Tras `AT+RESET` el HC-05 arranca según el nivel de EN. Para pasar a modo datos usa `HC05_EnterDataMode()`, no `HC05_Reset()`. Algunos clones aceptan `AT+RESET` pero no se reinician.

---

#### `HC05_GetAddress()` - Dirección Bluetooth

Lee la dirección Bluetooth del módulo (`AT+ADDR?`).

```c
HC05_Status_t HC05_GetAddress(char* address);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `address` | `char*` | Buffer de al menos `HC05_ADDR_SIZE` bytes (p. ej. `"98d3:31:fb1234"`) |

**Retorna**: `HC05_OK` si se leyó, `HC05_INVALID_PARAM` si `address` es NULL, `HC05_ERROR` si la respuesta no es válida o no cabe en el buffer.

---

#### `HC05_SetName()` / `HC05_GetName()` - Nombre

Establecen (`AT+NAME=`) y leen (`AT+NAME?`) el nombre visible al buscar dispositivos.

```c
HC05_Status_t HC05_SetName(const char* name);
HC05_Status_t HC05_GetName(char* name);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `name` (Set) | `const char*` | Nombre de 1 a 20 caracteres |
| `name` (Get) | `char*` | Buffer de al menos `HC05_NAME_SIZE` bytes |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `name` es NULL (o, en Set, vacío o mayor de 20 caracteres), `HC05_ERROR` (Get) si la respuesta no es válida o no cabe en el buffer.

> [!NOTE]
> Algunos clones guardan el nombre en mayúsculas: compara con `strcasecmp()` si verificas lo leído.

---

#### `HC05_SetRole()` / `HC05_GetRole()` - Rol

Configuran (`AT+ROLE=`) y leen (`AT+ROLE?`) el rol del módulo.

```c
HC05_Status_t HC05_SetRole(HC05_Role_t role);
HC05_Status_t HC05_GetRole(HC05_Role_t* role);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `role` | `HC05_Role_t` / `HC05_Role_t*` | Rol a configurar, o puntero donde se guarda el rol leído |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `role` está fuera de rango o es NULL, `HC05_ERROR` (Get) si la respuesta no es válida.

---

#### `HC05_SetPin()` / `HC05_GetPin()` - PIN de Emparejamiento

Establecen (`AT+PSWD=`) y leen (`AT+PSWD?`) el PIN de emparejamiento. `HC05_SetPin()` prueba primero con el PIN entre comillas y, si el módulo responde `ERROR`, sin comillas (según el firmware).

```c
HC05_Status_t HC05_SetPin(const char* pin);
HC05_Status_t HC05_GetPin(char* pin);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `pin` (Set) | `const char*` | PIN de exactamente 4 dígitos |
| `pin` (Get) | `char*` | Buffer de al menos `HC05_PIN_SIZE` bytes |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `pin` es NULL (o, en Set, no son 4 dígitos), `HC05_ERROR` (Get) si la respuesta no contiene 4 dígitos.

---

#### `HC05_ClearPairedDevices()` - Borrar Emparejamientos

Borra la lista de dispositivos emparejados (`AT+RMAAD`).

```c
HC05_Status_t HC05_ClearPairedDevices(void);
```

**Retorna**: `HC05_OK` si el módulo aceptó el comando.

---

#### `HC05_SetConnectMode()` / `HC05_GetConnectMode()` - Modo de Conexión

Configuran (`AT+CMODE=`) y leen (`AT+CMODE?`) el modo de conexión.

```c
HC05_Status_t HC05_SetConnectMode(HC05_ConnectMode_t mode);
HC05_Status_t HC05_GetConnectMode(HC05_ConnectMode_t* mode);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `mode` | `HC05_ConnectMode_t` / `HC05_ConnectMode_t*` | Modo a configurar, o puntero donde se guarda el modo leído |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `mode` está fuera de rango o es NULL, `HC05_ERROR` (Get) si la respuesta no es válida.

---

#### `HC05_SetFixedAddressToConnect()` / `HC05_GetFixedAddressConnected()` - Dirección Fija

Establecen (`AT+BIND=`) y leen (`AT+BIND?`) la dirección a la que se conecta el módulo con `HC05_CONNECT_MODE_FIXED`.

```c
HC05_Status_t HC05_SetFixedAddressToConnect(const char* address);
HC05_Status_t HC05_GetFixedAddressConnected(char* address);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `address` (Set) | `const char*` | Dirección `"NAP:UAP:LAP"` o `"NAP,UAP,LAP"` en hexadecimal, tal como la devuelve `HC05_GetAddress()` |
| `address` (Get) | `char*` | Buffer de al menos `HC05_ADDR_SIZE` bytes |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `address` es NULL (o, en Set, no tiene 3 campos hex de hasta 4, 2 y 6 dígitos), `HC05_ERROR` (Get) si la respuesta no es válida o no cabe en el buffer.

---

#### `HC05_SetDataBaudrate()` / `HC05_GetDataBaudrate()` - Baudrate de Datos

Configuran (`AT+UART=baud,0,0`) y leen (`AT+UART?`) el baudrate del modo datos guardado en el módulo.

```c
HC05_Status_t HC05_SetDataBaudrate(uint32_t baudrate);
HC05_Status_t HC05_GetDataBaudrate(uint32_t* baudrate);
```

| Parámetro | Tipo | Descripción | Rango |
|-----------|------|-------------|-------|
| `baudrate` | `uint32_t` / `uint32_t*` | Baudrate a configurar, o puntero donde se guarda el leído | 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200 |

**Retorna**: `HC05_OK` si se aplicó / leyó, `HC05_INVALID_PARAM` si `baudrate` no es uno de los admitidos o es NULL, `HC05_ERROR` (Get) si la respuesta no es `baud,stop,paridad`.

En clones que aplican el cambio al instante también en modo AT, `HC05_SetDataBaudrate()` reconfigura la UART del MCU al nuevo baudrate para seguir enviando comandos.

> [!WARNING]
> En algunos clones, `AT+UART?` no refleja el baudrate real del modo datos. Si en modo datos llegan bytes corruptos, prueba otros baudrates en `HC05_EnterDataMode()`.

---

#### `HC05_EnterDataMode()` - Paso a Modo Datos

Pasa el módulo a modo datos (Bluetooth transparente).

```c
HC05_Status_t HC05_EnterDataMode(uint32_t baudrate);
```

| Parámetro | Tipo | Descripción | Rango |
|-----------|------|-------------|-------|
| `baudrate` | `uint32_t` | Baudrate del modo datos (el configurado con `HC05_SetDataBaudrate()`) | 1200 – 115200 (valores admitidos) |

**Retorna**: `HC05_OK` si la UART quedó en modo datos, `HC05_INVALID_PARAM` si `baudrate` no es uno de los admitidos, `HC05_NOT_INITIALIZED` si el driver no está inicializado, `HC05_WRONG_MODE` si ya está en modo datos, `HC05_TIMEOUT` o `HC05_ERROR` si falla la reconfiguración de la UART o no se pudo armar la recepción por IT.

**Secuencia interna:**

1. EN en bajo **antes** del reinicio, para que el módulo arranque en modo datos.
2. Reinicio del módulo: corte de alimentación si se controla (funciona con cualquier firmware) o `AT+RESET` y 1.5 s de espera.
3. Reconfiguración de la UART del MCU al baudrate indicado.
4. Arranque de la recepción por interrupción hacia el buffer circular (vacío).

---

#### `HC05_SendData()` - Envío de Datos

Envía datos por Bluetooth (solo en modo datos).

```c
HC05_Status_t HC05_SendData(const uint8_t* data, uint16_t size);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `data` | `const uint8_t*` | Datos a enviar |
| `size` | `uint16_t` | Cantidad de bytes |

**Retorna**: `HC05_OK` si se enviaron, `HC05_INVALID_PARAM` si `data` es NULL o `size` es 0, `HC05_NOT_INITIALIZED`, `HC05_WRONG_MODE` si está en modo AT, `HC05_TIMEOUT` si la UART no terminó en `HC05_TIMEOUT_MS`, `HC05_ERROR` para cualquier otro fallo de la HAL.

---

#### `HC05_ReceiveData()` - Recepción de Longitud Fija

Lee exactamente `size` bytes del buffer circular (solo en modo datos). Espera hasta `timeout` ms; si no llegan, **no consume nada**: lo recibido sigue en el buffer para la siguiente llamada.

```c
HC05_Status_t HC05_ReceiveData(uint8_t* data, uint16_t size, uint32_t timeout);
```

| Parámetro | Tipo | Descripción | Rango |
|-----------|------|-------------|-------|
| `data` | `uint8_t*` | Buffer de destino | N/A |
| `size` | `uint16_t` | Cantidad exacta de bytes a leer | 1 – `HC05_RX_BUFFER_SIZE - 1` |
| `timeout` | `uint32_t` | Timeout en ms (`0` = no bloquea) | — |

**Retorna**: `HC05_OK` si se leyeron `size` bytes, `HC05_INVALID_PARAM` si `data` es NULL o `size` está fuera de rango, `HC05_NOT_INITIALIZED`, `HC05_WRONG_MODE` si está en modo AT, `HC05_TIMEOUT` si no había `size` bytes en `timeout` ms.

---

#### `HC05_ReceiveMessage()` - Recepción de Mensajes

Lee un mensaje de longitud desconocida del buffer circular (solo en modo datos). Un mensaje termina cuando la línea lleva `HC05_MSG_GAP_MS` sin bytes nuevos o cuando llenaría `data`. La pausa une los trozos en que el HC-05 entrega un mensaje largo.

```c
HC05_Status_t HC05_ReceiveMessage(uint8_t* data, uint16_t size, uint16_t* len, uint32_t timeout);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `data` | `uint8_t*` | Buffer de destino |
| `size` | `uint16_t` | Tamaño de `data` |
| `len` | `uint16_t*` | Bytes leídos (0 si no hay mensaje completo) |
| `timeout` | `uint32_t` | Timeout en ms (`0` = no bloquea) |

**Retorna**: `HC05_OK` si se leyó un mensaje (al menos un byte), `HC05_INVALID_PARAM` si `data` o `len` es NULL o `size` es 0, `HC05_NOT_INITIALIZED`, `HC05_WRONG_MODE` si está en modo AT, `HC05_TIMEOUT` si no hubo un mensaje completo en `timeout` ms.

Si el mensaje no se completa en `timeout` ms, se queda en el buffer y lo entrega una llamada posterior: con `timeout = 0` se puede consultar en cada vuelta del bucle principal sin bloquearlo.

---

#### `HC05_UART_RxCpltCallback()` - Callback de Recepción UART

Manejador de recepción UART — debe llamarse desde `HAL_UART_RxCpltCallback()` en `main.c`. Guarda el byte en el buffer circular y rearma la recepción. Ignora otras UART y no hace nada fuera del modo datos.

```c
void HC05_UART_RxCpltCallback(UART_HandleTypeDef* huart);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `huart` | `UART_HandleTypeDef*` | Handle UART pasado por el callback HAL |

> [!WARNING]
> Esta función se ejecuta en contexto de **interrupción (ISR)**. No agregues código bloqueante dentro de `HAL_UART_RxCpltCallback()`.

---

#### `HC05_UART_ErrorCallback()` - Callback de Error UART

Manejador de errores UART — debe llamarse desde `HAL_UART_ErrorCallback()` en `main.c`. Si la HAL abortó la recepción por un overrun (ORE), la rearma. Con errores no bloqueantes (ruido, framing) la HAL sigue recibiendo.

```c
void HC05_UART_ErrorCallback(UART_HandleTypeDef* huart);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `huart` | `UART_HandleTypeDef*` | Handle UART pasado por el callback HAL |

---

## Licencia

Este proyecto está bajo la licencia MIT. Consulta el archivo [LICENSE](../../LICENSE.md) para más detalles.

---

## Changelog

Todos los cambios notables de esta librería se documentan en esta sección.  
El formato está basado en [Keep a Changelog](https://keepachangelog.com/es-ES/1.1.0/).

---

### [2.0.0] - 10-12-2026

Reescritura de la librería con API documentada, validación de modo AT/datos, recepción por interrupción con buffer circular y mejor compatibilidad con clones. Incluye **cambios incompatibles** con la v1.2.

#### Added

- Recepción por interrupción en modo datos hacia un buffer circular de `HC05_RX_BUFFER_SIZE` bytes, con `HC05_UART_RxCpltCallback()` y `HC05_UART_ErrorCallback()`.
- `HC05_ReceiveMessage()`: lectura de mensajes de longitud desconocida, cerrados por una pausa de `HC05_MSG_GAP_MS`.
- `HC05_GetDataBaudrate()`: lectura del baudrate de datos (`AT+UART?`).
- `HC05_DeInit()` y el código de retorno `HC05_WRONG_MODE`.
- Control opcional de la alimentación del módulo (`HC_Power`) y esquemático del interruptor high-side en [docs/](docs/).

#### Changed

- **[BREAKING]** `HC05_ReceiveData()` ya no lee la UART por polling: lee del buffer circular que llena la recepción por IT. Hay que habilitar la interrupción global de la UART en CubeMX (NVIC) y llamar a `HC05_UART_RxCpltCallback(huart)` y `HC05_UART_ErrorCallback(huart)` desde `HAL_UART_RxCpltCallback()` y `HAL_UART_ErrorCallback()`. `size` debe ser menor que `HC05_RX_BUFFER_SIZE`; si no llegan `size` bytes devuelve `HC05_TIMEOUT` sin consumir nada.
- **[BREAKING]** Tipos renombrados: `HC05_ROLE_t` → `HC05_Role_t` y `HC05_Connected_Mode_t` → `HC05_ConnectMode_t`.
- **[BREAKING]** Códigos de retorno más específicos: lo que antes devolvía `HC05_ERROR` puede devolver ahora `HC05_NOT_INITIALIZED`, `HC05_INVALID_PARAM` o `HC05_WRONG_MODE` (p. ej. `HC05_SendData()` fuera de modo datos). Revisa las comparaciones con `== HC05_ERROR`.
- **[BREAKING]** `HC05.h` ya no incluye `stdbool.h` ni `stdlib.h`; inclúyelos en tu código si los usabas a través de la librería.
- `HC05_SetConnectMode(uint8_t)` → `HC05_SetConnectMode(HC05_ConnectMode_t)` y `HC05_SendData(uint8_t*, ...)` → `HC05_SendData(const uint8_t*, ...)` (compatibles con el código existente).
- `HC05_Init()` busca el módulo en todos los baudrates admitidos, empezando por 38400.
- `HC05_EnterDataMode()` reinicia el módulo cortando la alimentación si se controla, en lugar de depender de `AT+RESET`.
- `HC05.h` incluye `main.h` en lugar de un encabezado HAL de una familia concreta.

#### Fixed

- Compatibilidad con clones: `AT+PSWD` con y sin comillas, `AT+BIND` en formato `NAP,UAP,LAP` y seguimiento del módulo si aplica `AT+UART` al instante en modo AT.
- Parsing más robusto de las respuestas AT.

---
