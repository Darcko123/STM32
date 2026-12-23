# Comunicación UART en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![UART](https://img.shields.io/badge/Protocol-UART-yellow)](https://es.wikipedia.org/wiki/Universal_Asynchronous_Receiver-Transmitter)

Este documento presenta una guía completa para la implementación de la comunicación **UART (Universal Asynchronous Receiver/Transmitter)** en microcontroladores **STM32**, utilizando **STM32CubeIDE**.  
La guía está organizada por **modo de operación** (bloqueante, interrupción y DMA). Cada modo indica primero la configuración necesaria en STM32CubeMX y después los ejemplos de transmisión y recepción, incluyendo el uso de un buffer circular.

---

## Índice

- [Comunicación UART en STM32](#comunicación-uart-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Características Principales](#características-principales)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Configuración Común del Proyecto en STM32CubeIDE](#configuración-común-del-proyecto-en-stm32cubeide)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del USART1](#2-configuración-del-usart1)
    - [3. Generar el Código](#3-generar-el-código)
    - [4. Conexiones Físicas](#4-conexiones-físicas)
    - [Resumen de Configuración por Ejemplo](#resumen-de-configuración-por-ejemplo)
  - [Modo Bloqueante (Polling)](#modo-bloqueante-polling)
    - [Configuración en STM32CubeIDE](#configuración-en-stm32cubeide)
    - [Estructura del Ejemplo de Transmisión](#estructura-del-ejemplo-de-transmisión)
    - [Transmisión Básica](#transmisión-básica)
    - [Transmisión de Números](#transmisión-de-números)
    - [Transmisión de Datos con Casteo](#transmisión-de-datos-con-casteo)
    - [Transmisión con Colores en Terminal](#transmisión-con-colores-en-terminal)
    - [Recepción Bloqueante](#recepción-bloqueante)
  - [Modo por Interrupción (IT)](#modo-por-interrupción-it)
    - [Configuración en STM32CubeIDE](#configuración-en-stm32cubeide-1)
    - [Transmisión por Interrupción](#transmisión-por-interrupción)
    - [Recepción por Interrupción](#recepción-por-interrupción)
    - [Buffer Circular (Ring Buffer)](#buffer-circular-ring-buffer)
    - [Recepción por Interrupción con Buffer Circular](#recepción-por-interrupción-con-buffer-circular)
      - [Implementación](#implementación)
      - [Explicación del Funcionamiento](#explicación-del-funcionamiento)
  - [Modo DMA](#modo-dma)
    - [Configuración en STM32CubeIDE](#configuración-en-stm32cubeide-2)
    - [Recepción por DMA Circular con Detección de IDLE](#recepción-por-dma-circular-con-detección-de-idle)
      - [¿Por qué no basta con `HAL_UART_Receive_DMA`?](#por-qué-no-basta-con-hal_uart_receive_dma)
      - [Implementación](#implementación-1)
      - [Eventos de `HAL_UARTEx_RxEventCallback`](#eventos-de-hal_uartex_rxeventcallback)
      - [Explicación del Funcionamiento](#explicación-del-funcionamiento-1)
    - [Transmisión por DMA](#transmisión-por-dma)
  - [Comparación de Modos](#comparación-de-modos)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

El objetivo de este tutorial es guiar paso a paso en la configuración del entorno de desarrollo, la generación del código base con **STM32CubeIDE** y la implementación de diversas formas de comunicación UART utilizando las funciones de la capa de abstracción de hardware (HAL).  

Actualmente se cubren los siguientes apartados:
- **Modo bloqueante**: transmisión (básica, numérica, con casteo y con colores ANSI) y recepción.
- **Modo por interrupción**: transmisión no bloqueante, recepción de bloques fijos y recepción con buffer circular.
- **Modo DMA**: recepción por DMA circular con detección de IDLE y transmisión no bloqueante.

---

## Características Principales

- ✅ Configuración completa del protocolo UART, indicando qué requiere cada modo en STM32CubeMX.
- ✅ Ejemplos funcionales de transmisión y recepción.  
- ✅ Buffer circular (ring buffer) para recepción de mensajes de longitud variable.
- ✅ Recepción por DMA circular + IDLE con `HAL_UARTEx_ReceiveToIdle_DMA`.
- ✅ Transmisión no bloqueante con `HAL_UART_Transmit_IT` y `HAL_UART_Transmit_DMA`.
- ✅ Comparación entre modos bloqueante, interrupción y DMA.  
- ✅ Compatible con cualquier microcontrolador STM32 que disponga de USART/UART.

---

## Componentes Requeridos

- **STM32CubeIDE**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)  
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.  
- **Programador/depurador**: ST-Link V2.  
- **Fuente de alimentación**: 5 V.  
- **Convertidor TTL a USB** (cualquier modelo es válido).  

Ejemplo de convertidor sugerido:
![TTL_A_USB](/PerifericosBasicos/UART/images/TTL_USB.png)

---

## Configuración Común del Proyecto en STM32CubeIDE

Esta configuración es la base de **todos** los ejemplos. Cada modo agrega después sus propios ajustes (NVIC, DMA, GPIO).

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj.

### 2. Configuración del USART1
- Para la configuración del pin acceder a  `Pinout & Configuration` > `Connectivity` > `USART1`.
- En `Mode`, cambiar de `Disable` a `Asynchronous`.

>[!Note]
> El microcontrolador `STM32F411CEU6` no dispone de UART nativo, únicamente **USART**. Este protocolo admite comunicación síncrona, pero en este tutorial se emplea en modo asíncrono, funcionando como UART.

Parámetros predeterminados:

**Basic Parameters**
- `Baud Rate`: 115200
- `Word Length`: 8 Bits (including Parity)
- `Parity`: None
- `Stop Bits`: 1

**Advanced Parameters**
- `Data Direction`: Receive and Transmit
- `Over Sampling`: 16 Samples

![Parameter Settings](/PerifericosBasicos/UART/images/ParameterSettings.png)

Adicionalmente se configurarán automáticamente los pines `PA9` y `PA10` como:
- `PA9`: USART1_TX
- `PA10`: USART1_RX

De manera que el pinout quedaría de la siguiente manera:

![Pinout](/PerifericosBasicos/UART/images/Pinout.png)

### 3. Generar el Código
Una vez aplicados también los ajustes del modo elegido, haga clic en el icono de la llave amarilla para generar el código base.  
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 4. Conexiones Físicas

| STM32F411 | TTL |
| --------- | --- |
| `PA9` TX  | RX  |
| `PA10` RX | TX  |
| `GND`     | GND |

### Resumen de Configuración por Ejemplo

| Ejemplo | `USART1` Asynchronous | `USART1 global interrupt` (NVIC) | DMA `USART1_RX` | DMA `USART1_TX` | `PC13` GPIO_Output |
| --- | :---: | :---: | :---: | :---: | :---: |
| Transmisión bloqueante | ✅ | ❌ | ❌ | ❌ | ❌ |
| Recepción bloqueante | ✅ | ❌ | ❌ | ❌ | ✅ |
| Transmisión por interrupción | ✅ | ✅ | ❌ | ❌ | ❌ |
| Recepción por interrupción (eco) | ✅ | ✅ | ❌ | ❌ | ✅ |
| Recepción por interrupción + buffer circular | ✅ | ✅ | ❌ | ❌ | ✅ |
| Recepción por DMA circular + IDLE | ✅ | ✅ | ✅ Circular | ❌ | ✅ |
| Transmisión por DMA | ✅ | ✅ | ❌ | ✅ Normal | ❌ |

---

## Modo Bloqueante (Polling)

En el modo bloqueante, las funciones `HAL_UART_Transmit` y `HAL_UART_Receive` **no regresan** hasta terminar de enviar/recibir todos los datos o hasta que se agota el tiempo de espera (`Timeout`). Durante esa espera el CPU no puede ejecutar otras tareas.

### Configuración en STM32CubeIDE

- Sólo se requiere la [configuración común](#configuración-común-del-proyecto-en-stm32cubeide). El modo bloqueante **no** usa interrupciones ni DMA.
- Para el ejemplo de recepción: configurar `PC13` como `GPIO_Output` (LED integrado de la Black Pill), haciendo clic sobre el pin en la vista `Pinout`.

### Estructura del Ejemplo de Transmisión

El proyecto `UART_SendData` reúne los cuatro ejemplos de transmisión en funciones independientes (`Example_*`) que se llaman en secuencia desde el `while(1)`. Todas comparten un único buffer de texto, `buffer[32]`.

```C
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ANSI_COLOR_RED     "\x1b[31m"
#define ANSI_COLOR_GREEN   "\x1b[32m"
#define ANSI_COLOR_YELLOW  "\x1b[33m"
#define ANSI_COLOR_BLUE    "\x1b[34m"
#define ANSI_COLOR_RESET   "\x1b[0m"
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint8_t msg_basic[] = "Hello World\r\n";
uint8_t number_u8 = 123;
int     number_int = 65535;
char    buffer[32];   /* Buffer compartido por los ejemplos (incluye espacio para el '\0') */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
void Example_BasicText(void);
void Example_SendNumber_U8(uint8_t number);
void Example_SendNumber_Int(int number);
void Example_Colors(int number);
/* USER CODE END PFP */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* ... inicialización generada por CubeMX ... */

  /* USER CODE BEGIN 2 */
  /* Mensaje de inicio */
  uint8_t start_msg[] = "\r\n=== Ejemplo Integral UART STM32 ===\r\n";
  HAL_UART_Transmit(&huart1, start_msg, strlen((char*)start_msg), HAL_MAX_DELAY);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* 1. Transmisión básica */
    Example_BasicText();
    HAL_Delay(1000);

    /* 2. Transmisión de número uint8_t */
    Example_SendNumber_U8(number_u8);
    HAL_Delay(1000);

    /* 3. Transmisión de número int con casteo */
    Example_SendNumber_Int(number_int);
    HAL_Delay(1000);

    /* 4. Transmisión con colores ANSI */
    Example_Colors(number_int);
    HAL_Delay(5000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
```

Las funciones de cada ejemplo se implementan en la sección `/* USER CODE BEGIN 4 */` y se describen a continuación.

### Transmisión Básica

Envío de una cadena fija:

```C
/* USER CODE BEGIN 4 */
/**
 * @brief Transmisión básica de texto fijo.
 */
void Example_BasicText(void)
{
  HAL_UART_Transmit(&huart1, msg_basic, strlen((char*)msg_basic), HAL_MAX_DELAY);
}
```

`strlen()` espera un `char *`, por eso `msg_basic` (`uint8_t[]`) se castea a `(char*)`.

Parámetros de `HAL_UART_Transmit`:

```C
HAL_UART_Transmit(
    *huart,     //Puntero al Handler del UART
    *pData,     //Puntero a los datos a enviar
    Size,       //Tamaño de los datos a enviar
    Timeout     //Tiempo de espera
    );
```

### Transmisión de Números

Para enviar números se usa `snprintf()` para convertirlos a cadena en `buffer`. A diferencia de `sprintf()`, recibe el tamaño del buffer y nunca escribe fuera de él:

```C
/**
 * @brief Transmisión de un número entero de 0–255 (uint8_t).
 */
void Example_SendNumber_U8(uint8_t number)
{
  snprintf(buffer, sizeof(buffer), "Numero uint8_t: %d\r\n", number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
}
```

>[!Warning]
> El buffer debe tener espacio para **todos** los caracteres más el terminador `'\0'`. Por ejemplo, `"Numero uint8_t: 123\r\n"` ocupa 22 bytes: con `sprintf()` y un buffer más pequeño se escribiría fuera del arreglo, corrompiendo otras variables sin ningún aviso.

Configure una terminal serial con los mismos parámetros de STM32MX (por ejemplo, PuTTY).  

![SerialTerminal](/PerifericosBasicos/UART/images/SerialTerminal.png)

>[!Note]
>El puerto cambiará dependiendo de cada dispositivo. Ingresar a `Administrador de dispositivos` > `Puertos (COM y LPT)` y verificar el puerto en el que aparece `USB Serial Port`

Resultado:  
![Result](/PerifericosBasicos/UART/images/HelloWorld.png)

Recordar además que, como en C, se pueden agregar tabulaciones, saltos de línea y regreso al inicio de la línea, con las secuencias `\t`, `\n` y `\r`.

De manera que modificando un poco el código, el mensaje básico podría quedar:

```C
uint8_t msg_basic[] = "Hello\tWorld\r\n";
```

Y en terminal se podría ver:

![HelloWordTab](/PerifericosBasicos/UART/images/HelloWorldTab.png)

### Transmisión de Datos con Casteo

`HAL_UART_Transmit` espera un puntero a `uint8_t`. Como `buffer` es un arreglo `char`, se realiza un casteo `(uint8_t*)` para evitar advertencias. Este ejemplo envía un `int` cuyo valor no cabe en un `uint8_t`:

```C
/**
 * @brief Transmisión de un número entero grande (int) con casteo.
 */
void Example_SendNumber_Int(int number)
{
  snprintf(buffer, sizeof(buffer), "Numero int: %d\r\n", number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
}
```

### Transmisión con Colores en Terminal

Se pueden agregar colores utilizando las secuencias ANSI definidas en `/* USER CODE BEGIN PD */`. Cada línea termina con `ANSI_COLOR_RESET` para que la terminal regrese a su color normal:

```C
/**
 * @brief Ejemplo de colores en terminal mediante secuencias ANSI.
 */
void Example_Colors(int number)
{
  snprintf(buffer, sizeof(buffer), ANSI_COLOR_RED    "Rojo:   %d\r\n"   ANSI_COLOR_RESET, number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

  snprintf(buffer, sizeof(buffer), ANSI_COLOR_GREEN  "Verde:  %d\r\n"   ANSI_COLOR_RESET, number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

  snprintf(buffer, sizeof(buffer), ANSI_COLOR_YELLOW "Amarillo: %d\r\n" ANSI_COLOR_RESET, number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

  snprintf(buffer, sizeof(buffer), ANSI_COLOR_BLUE   "Azul:   %d\r\n"   ANSI_COLOR_RESET, number);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);
}
/* USER CODE END 4 */
```

>[!Note]
> Cada secuencia ANSI ocupa varios bytes: `"\x1b[33mAmarillo: 65535\r\n\x1b[0m"` son 26 caracteres más el `'\0'`. Tenga en cuenta las secuencias de color al dimensionar el buffer.

![TerminalColor](/PerifericosBasicos/UART/images/TerminalCOlor.png)


### Recepción Bloqueante

La recepción UART permite al microcontrolador recibir información enviada por otro dispositivo (por ejemplo, una PC, otro microcontrolador o un módulo Bluetooth). En el modo bloqueante, el microcontrolador **espera activamente** hasta que todos los datos han sido recibidos o hasta que se cumpla el tiempo de espera especificado.

```C
/* USER CODE BEGIN PV */
uint8_t RxData[20];
/* USER CODE END PV */


/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (HAL_UART_Receive(&huart1, RxData, 5, HAL_MAX_DELAY) == HAL_OK)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_UART_Transmit(&huart1, RxData, 5, HAL_MAX_DELAY);   // Echo
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}
```

Parámetros de `HAL_UART_Receive`:

```C
HAL_UART_Receive(
    *huart,     //Puntero al Handler del UART
    *pData,     //Puntero a los datos a recibir
    Size,       //Tamaño de los datos a recibir
    Timeout     //Tiempo de espera
  );
```

>[!Warning]
>Este método es bloqueante: el programa se detiene hasta que se recibe la cantidad de datos indicada.
> No es recomendable para aplicaciones en tiempo real o con múltiples tareas concurrentes.
>
> Además, los bytes que lleguen mientras el CPU **no** está dentro de `HAL_UART_Receive` (por ejemplo, durante un `HAL_Delay`) se pueden perder por *overrun*: el registro de datos solo guarda un byte. El propio eco también bloquea: transmitir 5 bytes a 115200 baudios tarda ~430 µs. Por eso el ejemplo no usa retardos y transmite exactamente los 5 bytes recibidos en lugar de usar `strlen`, ya que el buffer no termina en `'\0'`.
>
> Ojo: la mayoría de las terminales añaden `\r\n` al enviar, y esos bytes cuentan dentro de los 5. Si se envía `hola1\r\n`, `\r` y `\n` llegan durante el eco: el `\n` puede perderse y el `\r` queda como primer byte del siguiente bloque.

---

## Modo por Interrupción (IT)

En el modo por interrupción, las funciones `HAL_UART_Transmit_IT` y `HAL_UART_Receive_IT` **inician** la operación y regresan de inmediato. El USART genera una interrupción por cada byte; la HAL lo atiende en segundo plano y, al terminar el bloque completo, llama a un *callback* (`HAL_UART_TxCpltCallback` o `HAL_UART_RxCpltCallback`). El CPU queda libre para otras tareas mientras tanto.

### Configuración en STM32CubeIDE

Partiendo de la [configuración común](#configuración-común-del-proyecto-en-stm32cubeide):

1. **NVIC**: en `Pinout & Configuration` > `Connectivity` > `USART1` > `NVIC Settings`, habilitar `USART1 global interrupt` ✅.
2. **GPIO** (sólo para los ejemplos de recepción): configurar `PC13` como `GPIO_Output`.

>[!Important]
> Sin `USART1 global interrupt` las funciones `_IT` regresan `HAL_OK`, pero la interrupción nunca se atiende: los callbacks no se ejecutan, la recepción nunca termina y, en transmisión, el USART se queda en estado ocupado (`HAL_BUSY`) para siempre.

### Transmisión por Interrupción

`HAL_UART_Transmit` bloquea al CPU mientras se envía cada byte (~87 µs por byte a 115200 baudios). `HAL_UART_Transmit_IT()` inicia el envío y regresa de inmediato; al terminar, la HAL ejecuta `HAL_UART_TxCpltCallback()`.

El proyecto `UART_Send_IT` envía un contador cada 500 ms a través de la función `UART_Send()`, que copia el mensaje a un buffer global e inicia la transmisión por interrupción.

```C
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
char     tx_buf[64];     /* Debe ser global: la interrupción lo lee después de que UART_Send() regresa */
uint32_t contador = 0;
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
void UART_Send(const char *s);
/* USER CODE END PFP */

int main(void)
{
  /* ... inicialización generada por CubeMX ... */

  /* USER CODE BEGIN 2 */
  UART_Send("\r\n=== Transmision por interrupcion ===\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    char msg[32];
    snprintf(msg, sizeof(msg), "Contador: %lu\r\n", contador++);
    UART_Send(msg);   /* Regresa de inmediato; el envío continúa en segundo plano */

    HAL_Delay(500);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Envía una cadena sin esperar a que termine la transmisión.
 *        Sólo espera si todavía se está enviando el mensaje anterior.
 */
void UART_Send(const char *s)
{
  while (huart1.gState != HAL_UART_STATE_READY)
  {
    /* Transmisión anterior en curso: tx_buf todavía se está leyendo */
  }

  uint16_t len = (uint16_t)strlen(s);
  if (len > sizeof(tx_buf))
  {
    len = sizeof(tx_buf);
  }
  memcpy(tx_buf, s, len);
  HAL_UART_Transmit_IT(&huart1, (uint8_t *)tx_buf, len);
}

/* USER CODE END 4 */
```

`msg` puede ser una variable local porque `UART_Send()` la copia a `tx_buf` antes de regresar. El `HAL_Delay(500)` sólo marca el ritmo del ejemplo: `UART_Send()` regresa en unos cuantos microsegundos, mientras que los ~13 bytes de cada mensaje tardan ~1.1 ms en salir por la línea.

>[!Note]
> `contador` es `uint32_t`, que en `arm-none-eabi-gcc` equivale a `unsigned long`; por eso el formato es `%lu`.

Reglas para la transmisión no bloqueante (aplican también al [modo DMA](#transmisión-por-dma)):

1. **El buffer debe permanecer válido hasta `HAL_UART_TxCpltCallback()`**. Por eso `UART_Send()` copia el mensaje a `tx_buf` (global) en lugar de transmitir directamente una variable local, que dejaría de existir al salir de la función mientras la interrupción aún la lee.
2. **No modificar `tx_buf` mientras se transmite**: si se llama a `HAL_UART_Transmit_IT()` con una transmisión en curso, la HAL regresa `HAL_BUSY` y el mensaje se pierde. `UART_Send()` lo evita esperando a que `gState` vuelva a `HAL_UART_STATE_READY`.
3. **TX y RX son independientes**: el USART maneja estados separados (`gState` para TX, `RxState` para RX), por lo que la transmisión no bloqueante puede convivir con cualquier modo de recepción.

>[!Note]
> `UART_Send()` sólo espera cuando se envían mensajes más rápido de lo que la línea puede transmitirlos. Si eso ocurre con frecuencia, el siguiente paso es una cola de transmisión (otro buffer circular) que se vacía desde `HAL_UART_TxCpltCallback()`.

### Recepción por Interrupción

El USART se configura para generar una interrupción por byte, y la HAL llama a `HAL_UART_RxCpltCallback()` cuando se completa el bloque solicitado. El ejemplo hace eco de cada bloque de 5 bytes mientras el LED parpadea en el `while(1)`.

```C
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
uint8_t RxData[5];
uint8_t TxData[5];   /* Copia para el eco: RxData se reutiliza al reiniciar la recepción */
/* USER CODE END PV */


/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 2 */
  HAL_UART_Receive_IT(&huart1, RxData, sizeof(RxData));  /* Inicia recepción por interrupción */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* El CPU queda libre: el LED parpadea mientras la recepción ocurre en segundo plano */
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */
/**
 * @brief Se ejecuta (en contexto de interrupción) al recibir los 5 bytes.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    memcpy(TxData, RxData, sizeof(TxData));
    HAL_UART_Transmit_IT(&huart1, TxData, sizeof(TxData));  /* Eco no bloqueante */
    HAL_UART_Receive_IT(&huart1, RxData, sizeof(RxData));   /* Reinicia la recepción */
  }
}

/**
 * @brief Un overrun (ORE) cancela la recepción por IT en el F4: hay que reiniciarla.
 *        Con otros errores (ruido, framing) la recepción sigue activa y esta llamada sólo regresa HAL_BUSY.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UART_Receive_IT(&huart1, RxData, sizeof(RxData));
  }
}
/* USER CODE END 4 */
```

**Funcionamiento:**
- `HAL_UART_RxCpltCallback()` se llama desde la interrupción cuando llegan los 5 bytes. Copia los datos a `TxData` y hace el eco con `HAL_UART_Transmit_IT` (ver [Transmisión por Interrupción](#transmisión-por-interrupción)) para no bloquear dentro de la interrupción (con `HAL_UART_Transmit` el CPU se quedaría esperando dentro del ISR).
- El eco se envía desde una copia porque `RxData` se vuelve a llenar en cuanto se reinicia la recepción (regla 1 de la transmisión no bloqueante).
- `HAL_UART_ErrorCallback()` reinicia la recepción: en el STM32F4 un error de overrun cancela la recepción por interrupción y, sin este callback, el programa deja de recibir para siempre.

Parámetros de `HAL_UART_Receive_IT`:

```C
HAL_UART_Receive_IT(
  *huart,     //Puntero al Handler del UART
  *pData,     //Puntero a los datos a recibir
  Size,       //Tamaño de los datos a recibir
);
```
> **Ventaja**: el CPU no se bloquea y puede realizar otras tareas mientras se espera la recepción.
> 
> Ideal para sistemas multitarea, controladores de sensores o comunicación continua.

>[!Warning]
> Con `HAL_UART_Receive_IT(&huart1, RxData, 5)` el callback sólo se ejecuta cuando llegan **exactamente 5 bytes**. Si el otro dispositivo envía mensajes de longitud variable, los bytes quedan "a medias" esperando a completar el bloque. Además, `RxData` se sobrescribe en cada recepción: si el programa principal no lo procesa a tiempo, se pierden datos. Ambos problemas se resuelven con un **buffer circular**, descrito a continuación.

### Buffer Circular (Ring Buffer)

Un **buffer circular** es un arreglo de tamaño fijo que se recorre con dos índices:

- `head` (cabeza): posición donde el **productor** escribe el siguiente byte (la interrupción o el DMA).
- `tail` (cola): posición donde el **consumidor** lee el siguiente byte (el `while(1)`).

Al llegar al final del arreglo, ambos índices regresan a la posición `0`, de forma que el espacio se reutiliza indefinidamente sin mover datos.

```
           tail                 head
            ↓                    ↓
 ┌───┬───┬───┬───┬───┬───┬───┬───┬───┬───┐
 │   │   │ H │ o │ l │ a │ \n│   │   │   │
 └───┴───┴───┴───┴───┴───┴───┴───┴───┴───┘
            └──── datos pendientes ──┘
```

| Condición | Significado |
| --- | --- |
| `head == tail` | Buffer **vacío**: no hay datos por leer. |
| `(head + 1) % N == tail` | Buffer **lleno**: escribir otro byte pisaría datos no leídos. |
| `(head - tail) & (N - 1)` | Cantidad de bytes pendientes (con `N` potencia de 2; en general `(head + N - tail) % N`). |

Reglas para usarlo de forma segura entre una interrupción y el programa principal (un productor, un consumidor):

1. **Sólo el productor modifica `head`** y **sólo el consumidor modifica `tail`**. Así no se necesita deshabilitar interrupciones.
2. Ambos índices se declaran `volatile`, porque se modifican fuera del flujo normal del programa.
3. El tamaño `N` se elige como **potencia de 2** (64, 128, 256...) para reemplazar el módulo `% N` por una máscara `& (N - 1)`, que es más rápida.
4. El tamaño debe cubrir el peor caso de bytes que pueden llegar mientras el `while(1)` está ocupado en otras tareas.

El buffer circular se usa igual con **interrupciones** y con **DMA**; lo único que cambia es quién avanza `head`.

### Recepción por Interrupción con Buffer Circular

En este modo se solicita la recepción de **un solo byte** con `HAL_UART_Receive_IT`. Cada vez que llega un byte, el callback lo guarda en el buffer circular, avanza `head` y vuelve a solicitar el siguiente byte. El `while(1)` consume los datos a su ritmo, sin bloquear.

La configuración en CubeMX es la misma del [modo por interrupción](#configuración-en-stm32cubeide-1): `USART1 global interrupt` habilitado y `PC13` como `GPIO_Output`.

#### Implementación

El ejemplo recibe comandos de texto terminados en `\r` o `\n` (por ejemplo `ON`, `OFF`, `TOGGLE`) y controla el LED de `PC13`.

```C
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RX_BUF_SIZE   128U                 /* Potencia de 2 */
#define RX_MASK       (RX_BUF_SIZE - 1U)
#define LINEA_MAX     32U
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
uint8_t           rx_buf[RX_BUF_SIZE];     /* Buffer circular */
volatile uint16_t rx_head = 0;             /* Lo escribe sólo la interrupción */
volatile uint16_t rx_tail = 0;             /* Lo escribe sólo el while(1) */
volatile uint32_t rx_perdidos = 0;         /* Bytes descartados por buffer lleno */
uint8_t           rx_byte;                 /* Byte que recibe la HAL */
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
static int  RX_GetByte(uint8_t *c);
static void Procesar_Linea(const char *linea);
/* USER CODE END PFP */

int main(void)
{
  /* ... inicialización generada por CubeMX ... */

  /* USER CODE BEGIN 2 */
  __HAL_UART_CLEAR_OREFLAG(&huart1);           /* Descarta un overrun previo al arranque */
  HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   /* Solicita el primer byte */

  char     linea[LINEA_MAX];
  uint16_t len = 0;
  uint8_t  c;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* Consume todo lo que haya llegado, sin esperar */
    while (RX_GetByte(&c))
    {
      if (c == '\r' || c == '\n')
      {
        if (len > 0)
        {
          linea[len] = '\0';
          Procesar_Linea(linea);
          len = 0;
        }
      }
      else if (len < LINEA_MAX - 1)
      {
        linea[len++] = (char)c;
      }
    }

    /* Aquí el CPU queda libre para otras tareas */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Se ejecuta en la interrupción cada vez que llega un byte.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint16_t siguiente = (rx_head + 1U) & RX_MASK;

    if (siguiente != rx_tail)              /* ¿Hay espacio? */
    {
      rx_buf[rx_head] = rx_byte;
      rx_head = siguiente;
    }
    else
    {
      rx_perdidos++;                       /* Buffer lleno: se descarta el byte */
    }

    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   /* Solicita el siguiente byte */
  }
}

/**
 * @brief Un overrun (ORE) detiene la recepción por IT: hay que reiniciarla.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
  }
}

/**
 * @brief Extrae un byte del buffer circular.
 * @retval 1 si se leyó un byte, 0 si el buffer está vacío.
 */
static int RX_GetByte(uint8_t *c)
{
  if (rx_tail == rx_head)
  {
    return 0;
  }
  *c = rx_buf[rx_tail];
  rx_tail = (rx_tail + 1U) & RX_MASK;
  return 1;
}

/**
 * @brief Interpreta un comando recibido y responde por UART.
 */
static void Procesar_Linea(const char *linea)
{
  const char *resp;

  if (strcmp(linea, "ON") == 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* LED activo en bajo */
    resp = "LED encendido\r\n";
  }
  else if (strcmp(linea, "OFF") == 0)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    resp = "LED apagado\r\n";
  }
  else if (strcmp(linea, "TOGGLE") == 0)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    resp = "LED conmutado\r\n";
  }
  else
  {
    resp = "Comando desconocido\r\n";
  }

  HAL_UART_Transmit(&huart1, (uint8_t *)resp, strlen(resp), 100);
}

/* USER CODE END 4 */
```

#### Explicación del Funcionamiento

1. **Arranque**: `HAL_UART_Receive_IT(&huart1, &rx_byte, 1)` deja al USART esperando un byte sin bloquear al CPU.
2. **Productor (ISR)**: al llegar el byte, la HAL llama a `HAL_UART_RxCpltCallback()`. El callback copia `rx_byte` en `rx_buf[rx_head]`, avanza `head` y vuelve a solicitar otro byte. Si el buffer está lleno, el byte se descarta y se incrementa `rx_perdidos` (útil durante la depuración para dimensionar `RX_BUF_SIZE`).
3. **Consumidor (`while(1)`)**: `RX_GetByte()` extrae los bytes pendientes y los acumula en `linea` hasta encontrar `\r` o `\n`. Las terminales envían uno u otro (o ambos) según su configuración; las líneas vacías se ignoran.
4. **Respuesta**: `Procesar_Linea()` se ejecuta desde el `while(1)`, no desde la interrupción, por lo que puede usar `HAL_UART_Transmit` bloqueante (o `UART_Send()` de [Transmisión por Interrupción](#transmisión-por-interrupción)).
5. **Errores**: en el STM32F4 un error de **overrun** (llegó un byte antes de leer el anterior) cancela la recepción. `HAL_UART_ErrorCallback()` limpia la bandera y la reinicia; sin este callback, la recepción se detiene para siempre tras el primer error.

>[!Note]
> Este método genera **una interrupción por byte**. A 115200 baudios eso son ~11 500 interrupciones por segundo en ráfagas continuas, lo cual es manejable para el STM32F411 a 100 MHz, pero a velocidades mayores o con mucho tráfico conviene usar DMA.

---

## Modo DMA

Con **DMA (Direct Memory Access)** un controlador dedicado copia los bytes entre el USART y la RAM sin intervención del CPU. En lugar de una interrupción por byte, sólo hay interrupciones en puntos clave (mitad del buffer, fin del buffer, línea inactiva o fin de transmisión).

### Configuración en STM32CubeIDE

Partiendo de la [configuración común](#configuración-común-del-proyecto-en-stm32cubeide):

**1. NVIC**

- En `Connectivity` > `USART1` > `NVIC Settings`, habilitar `USART1 global interrupt` ✅. Es **obligatorio** aunque se use DMA:
  - En recepción, el evento **IDLE** llega por la interrupción del USART, no por la del DMA.
  - En transmisión, la HAL marca el fin del envío (y vuelve `gState` a `READY`) en la interrupción del USART. Sin ella, `UART_Send()` se queda esperando para siempre.

**2. DMA Settings**

En `Connectivity` > `USART1` > `DMA Settings`, presionar `Add` una vez por cada dirección que se vaya a usar:

| Parámetro | `USART1_RX` (recepción) | `USART1_TX` (transmisión) |
| --- | --- | --- |
| `Stream` | DMA2 Stream 2 (por defecto; también admite Stream 5) | DMA2 Stream 7 |
| `Direction` | Peripheral To Memory | Memory To Peripheral |
| `Priority` | Low (o mayor si hay otros DMA activos) | Low |
| `Mode` | **Circular** | **Normal** |
| `Increment Address` | Memory ✅ — Peripheral ❌ | Memory ✅ — Peripheral ❌ |
| `Data Width` | Byte / Byte | Byte / Byte |
| `Use Fifo` | ❌ | ❌ |

Al agregar cada DMA, CubeMX habilita automáticamente su interrupción (`DMA2 stream2 global interrupt` y/o `DMA2 stream7 global interrupt`) en el NVIC.

**3. Orden de inicialización**

- En `Project Manager` > `Advanced Settings` > `Generated Function Calls`, verificar que `MX_DMA_Init` aparezca **antes** que `MX_USART1_UART_Init`. Algunas versiones de CubeMX generan el orden inverso y entonces el DMA no funciona; el orden se cambia con las flechas de esa lista.

**4. GPIO**

- Configurar `PC13` como `GPIO_Output` para el ejemplo de comandos.

**5. Paquete de firmware**

- `HAL_UARTEx_ReceiveToIdle_DMA()` requiere el paquete **STM32Cube FW_F4 V1.26.0** o posterior, y `HAL_UARTEx_GetRxEventType()` uno más reciente. Si el compilador no encuentra estas funciones, actualice el paquete en `Help` > `Manage Embedded Software Packages` y migre el proyecto (`Project Manager` > `Firmware Package Name and Version`).

### Recepción por DMA Circular con Detección de IDLE

#### ¿Por qué no basta con `HAL_UART_Receive_DMA`?

`HAL_UART_Receive_DMA(&huart1, buf, N)` sólo avisa cuando se reciben **exactamente N bytes**, igual que la versión por interrupción. Con mensajes de longitud variable el programa no se entera de los datos hasta completar el bloque.

La solución es combinar dos mecanismos del hardware:

- **DMA en modo circular**: el DMA copia cada byte recibido a un arreglo en RAM y, al llegar al final, vuelve a empezar desde el inicio automáticamente. Ese arreglo **es** el [buffer circular](#buffer-circular-ring-buffer); el DMA actúa como productor y no interviene el CPU.
- **Detección de línea inactiva (IDLE)**: el USART genera un evento cuando la línea RX permanece en reposo durante el tiempo de un carácter después de recibir datos, es decir, cuando **termina un mensaje**, sin importar su longitud.

La HAL integra ambos en `HAL_UARTEx_ReceiveToIdle_DMA()`, que notifica mediante `HAL_UARTEx_RxEventCallback()`.

#### Implementación

El ejemplo es el mismo intérprete de comandos de la [recepción por interrupción con buffer circular](#recepción-por-interrupción-con-buffer-circular): `Procesar_Linea()` no cambia y el `while(1)` sólo agrega el descarte de datos tras un error. Lo que cambia es el productor.

```C
/* USER CODE BEGIN PD */
#define RX_BUF_SIZE   128U                 /* Potencia de 2 */
#define RX_MASK       (RX_BUF_SIZE - 1U)
#define LINEA_MAX     32U
/* USER CODE END PD */

/* USER CODE BEGIN PV */
uint8_t           rx_buf[RX_BUF_SIZE];     /* Buffer circular: lo llena el DMA */
volatile uint16_t rx_head = 0;             /* Posición de escritura del DMA */
volatile uint16_t rx_tail = 0;             /* Lo escribe sólo el while(1) */
volatile uint8_t  rx_reiniciado = 0;       /* La recepción se reinició tras un error */
/* USER CODE END PV */

int main(void)
{
  /* ... inicialización generada por CubeMX (MX_DMA_Init debe ir antes de MX_USART1_UART_Init) ... */

  /* USER CODE BEGIN 2 */
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buf, RX_BUF_SIZE);

  char     linea[LINEA_MAX];
  uint16_t len = 0;
  uint8_t  c;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* Tras un error se descarta lo pendiente, incluida la línea a medias */
    if (rx_reiniciado)
    {
      rx_reiniciado = 0;
      rx_tail = rx_head;
      len = 0;
    }

    /* El resto es idéntico al ejemplo por interrupción: while (RX_GetByte(&c)) { ... } */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Evento de recepción: mitad del buffer (HT), fin del buffer (TC) o línea inactiva (IDLE).
 * @param Size Posición del DMA dentro de rx_buf (de 1 a RX_BUF_SIZE), NO la cantidad de bytes nuevos.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    rx_head = Size & RX_MASK;              /* Size == RX_BUF_SIZE equivale a la posición 0 */
  }
}

/**
 * @brief En modo DMA cualquier error (ruido, framing, overrun) aborta la recepción.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    /* Sólo si la recepción fue abortada (un error de TX no la detiene) */
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buf, RX_BUF_SIZE) == HAL_OK)
    {
      rx_head = 0;                         /* El DMA vuelve a escribir desde el inicio */
      rx_reiniciado = 1;
    }
  }
}

/**
 * @brief Extrae un byte del buffer circular.
 * @retval 1 si se leyó un byte, 0 si el buffer está vacío.
 */
static int RX_GetByte(uint8_t *c)
{
  if (rx_reiniciado || rx_tail == rx_head) /* Tras un error, el while(1) descarta lo pendiente */
  {
    return 0;
  }
  *c = rx_buf[rx_tail];
  rx_tail = (rx_tail + 1U) & RX_MASK;
  return 1;
}

/* Procesar_Linea() idéntica al ejemplo por interrupción */

/* USER CODE END 4 */
```

#### Eventos de `HAL_UARTEx_RxEventCallback`

Con el DMA en modo circular, el callback se ejecuta en tres situaciones. En todas, `Size` indica **hasta qué posición** ha escrito el DMA:

| Evento | Cuándo ocurre | Valor de `Size` |
| --- | --- | --- |
| `HAL_UART_RXEVENT_HT` | El DMA llenó la mitad del buffer | `RX_BUF_SIZE / 2` |
| `HAL_UART_RXEVENT_TC` | El DMA llenó el buffer completo (y vuelve al inicio) | `RX_BUF_SIZE` |
| `HAL_UART_RXEVENT_IDLE` | La línea quedó en reposo tras recibir datos | Posición actual del DMA |

Si se necesita distinguirlos, el tipo de evento se obtiene con `HAL_UARTEx_GetRxEventType(huart)`.

Los eventos **HT** y **TC** garantizan que `head` se actualice aunque llegue un flujo continuo sin pausas (sin IDLE), por eso conviene dejarlos habilitados.

#### Explicación del Funcionamiento

1. **Arranque**: `HAL_UARTEx_ReceiveToIdle_DMA()` se llama **una sola vez**. En modo circular la HAL no detiene el DMA al recibir el evento IDLE, por lo que no hay que volver a solicitar la recepción en el callback (a diferencia del modo por interrupción).
2. **Productor (DMA)**: el DMA copia cada byte en `rx_buf` sin intervención del CPU. El CPU sólo se interrumpe en los eventos HT, TC e IDLE para actualizar `rx_head`.
3. **Consumidor (`while(1)`)**: igual que en el modo por interrupción. `rx_head` y `rx_tail` usan el mismo arreglo, así que no hay copias intermedias.
4. **Errores**: en modo DMA, la HAL del STM32F4 considera bloqueante **cualquier** error de recepción (por ejemplo, un *framing error* al desconectar el cable del convertidor TTL) y aborta el DMA. `HAL_UART_ErrorCallback()` reinicia la recepción, que vuelve a escribir desde la posición `0`; por eso el `while(1)` descarta lo que quedaba pendiente, incluida la línea a medias.

>[!Warning]
> El DMA **no sabe** dónde está `tail`: si el `while(1)` tarda demasiado en consumir, el DMA da la vuelta y sobrescribe datos no leídos sin generar ningún error. Elija `RX_BUF_SIZE` mayor que la cantidad de bytes que pueden llegar durante la tarea más larga del `while(1)`.
>
> A 115200 baudios llegan ~11.5 bytes por milisegundo: un `HAL_Delay(10)` en el lazo principal ya requiere un buffer de al menos 128 bytes.

### Transmisión por DMA

El proyecto `UART_Send_DMA` es el mismo contador de [Transmisión por Interrupción](#transmisión-por-interrupción): el `while(1)` no cambia y `UART_Send()` sólo reemplaza `HAL_UART_Transmit_IT` por `HAL_UART_Transmit_DMA`. El resto de la diferencia está en la [configuración de CubeMX](#configuración-en-stm32cubeide-2) (`USART1_TX` en modo **Normal**).

```C
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
char     tx_buf[64];     /* Debe ser global: el DMA lo lee después de que UART_Send() regresa */
uint32_t contador = 0;
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
void UART_Send(const char *s);
/* USER CODE END PFP */

int main(void)
{
  /* ... inicialización generada por CubeMX (MX_DMA_Init debe ir antes de MX_USART1_UART_Init) ... */

  /* USER CODE BEGIN 2 */
  UART_Send("\r\n=== Transmision por DMA ===\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    char msg[32];
    snprintf(msg, sizeof(msg), "Contador: %lu\r\n", contador++);
    UART_Send(msg);   /* Regresa de inmediato; el DMA continúa el envío en segundo plano */

    HAL_Delay(500);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Envía una cadena por DMA sin esperar a que termine la transmisión.
 *        Sólo espera si todavía se está enviando el mensaje anterior.
 */
void UART_Send(const char *s)
{
  while (huart1.gState != HAL_UART_STATE_READY)
  {
    /* Transmisión anterior en curso: el DMA todavía está leyendo tx_buf */
  }

  uint16_t len = (uint16_t)strlen(s);
  if (len > sizeof(tx_buf))
  {
    len = sizeof(tx_buf);
  }
  memcpy(tx_buf, s, len);
  HAL_UART_Transmit_DMA(&huart1, (uint8_t *)tx_buf, len);
}

/* USER CODE END 4 */
```

Parámetros de `HAL_UART_Transmit_DMA`:

```C
HAL_UART_Transmit_DMA(
  *huart,     //Puntero al Handler del UART
  *pData,     //Puntero a los datos a enviar
  Size        //Tamaño de los datos a enviar
);
```

El DMA envía el bloque completo sin intervención del CPU. En lugar de una interrupción por byte, sólo hay tres por bloque, sin importar su longitud:

1. **Mitad de la transferencia** (DMA): la HAL ejecuta `HAL_UART_TxHalfCpltCallback()`, que este ejemplo no usa.
2. **Fin de la transferencia** (DMA): el último byte ya se copió al USART, pero todavía no termina de salir por la línea.
3. **Fin de la transmisión** (USART): `gState` vuelve a `READY` y la HAL ejecuta `HAL_UART_TxCpltCallback()`.

Puntos a considerar:

- Aplican las mismas [reglas de la transmisión no bloqueante](#transmisión-por-interrupción): `tx_buf` global, sin modificarlo hasta que `gState` vuelva a `READY`.
- La transmisión por DMA puede convivir con la recepción por DMA circular: cada dirección usa su propio stream (DMA2 Stream 7 para TX y DMA2 Stream 2 para RX).
- Requiere `USART1 global interrupt` habilitado además de la interrupción del DMA (ver [Configuración](#configuración-en-stm32cubeide-2)).

---

## Comparación de Modos

**Recepción**

| Característica | Bloqueante (`HAL_UART_Receive`) | Interrupción + buffer circular | DMA circular + IDLE |
| --- | --- | --- | --- |
| Tipo de ejecución | Bloqueante | No bloqueante | No bloqueante |
| Interrupciones | Ninguna | Una por byte | HT, TC e IDLE (pocas por mensaje) |
| Uso de CPU | Alto (espera activa) | Medio | Mínimo |
| Mensajes de longitud variable | No (tamaño fijo) | Sí | Sí |
| Detección de buffer lleno | — | Sí (`rx_perdidos`) | No (el DMA sobrescribe) |
| Recursos adicionales | Ninguno | NVIC | NVIC + un stream de DMA |
| Recomendado para | Pruebas simples | Tráfico bajo o moderado, comandos | Tráfico alto o continuo (GPS, módulos, telemetría) |

**Transmisión**

| Característica | Bloqueante (`HAL_UART_Transmit`) | Interrupción (`HAL_UART_Transmit_IT`) | DMA (`HAL_UART_Transmit_DMA`) |
| --- | --- | --- | --- |
| Tipo de ejecución | Bloqueante (~87 µs por byte a 115200) | No bloqueante | No bloqueante |
| Interrupciones | Ninguna | Una por byte | Tres por bloque (mitad, fin del DMA y fin de transmisión) |
| Uso de CPU | Alto (espera activa) | Medio | Mínimo |
| Buffer de datos | Puede ser local | Global hasta `TxCpltCallback` | Global hasta `TxCpltCallback` |
| Recursos adicionales | Ninguno | NVIC | NVIC + un stream de DMA |
| Recomendado para | Mensajes cortos y esporádicos | Mensajes cortos frecuentes | Mensajes largos o frecuentes |

---

## Consideraciones Importantes

- **Habilite siempre `USART1 global interrupt`** en el NVIC para los modos IT y DMA. Sin ella no hay callbacks (y en DMA tampoco hay evento IDLE ni fin de transmisión).
- **Implemente `HAL_UART_ErrorCallback()`**: en el STM32F4 un overrun (en IT) o cualquier error (en DMA) detiene la recepción sin aviso.
- **Filtre por instancia** (`huart->Instance == USART1`) en cada callback: los callbacks de la HAL son compartidos por todos los USART del microcontrolador.
- **No llame funciones bloqueantes dentro de los callbacks** (`HAL_Delay`, `HAL_UART_Transmit`, `printf`): se ejecutan dentro de una interrupción. El callback sólo debe mover datos o levantar banderas; el procesamiento se hace en el `while(1)`.
- **Dimensione los buffers de texto** con espacio para el `'\0'` y use `snprintf()` en lugar de `sprintf()`.
- **Orden de inicialización**: con DMA, `MX_DMA_Init()` debe ejecutarse antes de `MX_USART1_UART_Init()` (ver [Configuración del modo DMA](#configuración-en-stm32cubeide-2)).
- **`Size` en `HAL_UARTEx_RxEventCallback` es una posición**, no la cantidad de bytes nuevos: en modo circular los bytes nuevos son los que hay entre la posición anterior y `Size`.

---

## Estructura del Directorio

```
UART/
├── images/
├── README.md
├── UART_SendData/                  # Modo bloqueante: transmisión (texto, números, colores ANSI)
├── UART_Receive/                   # Modo bloqueante: recepción con eco
├── UART_Send_IT/                   # Modo IT: transmisión no bloqueante con UART_Send()
├── UART_Receive_IT/                # Modo IT: recepción de bloques de 5 bytes con eco
├── UART_Receive_IT_BufferCircular/ # Modo IT: recepción con buffer circular
├── UART_Receive_DMA/               # Modo DMA: recepción circular + IDLE
└── UART_Send_DMA/                  # Modo DMA: transmisión no bloqueante con UART_Send()
```

Cada carpeta incluye un proyecto creado con **STM32CubeIDE**, listo para su importación.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
