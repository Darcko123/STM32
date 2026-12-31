# Comunicación SPI en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![SPI](https://img.shields.io/badge/Protocol-SPI-yellow)](https://es.wikipedia.org/wiki/Serial_Peripheral_Interface)

Guía para aprender a usar el bus **SPI** en un **STM32** desde cero, con **STM32CubeIDE** y las funciones HAL. El ejemplo principal sólo necesita **un cable**: el STM32 se envía datos a sí mismo y comprueba que llegan bien.

---

## Índice

- [Comunicación SPI en STM32](#comunicación-spi-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es SPI?](#qué-es-spi)
    - [Enviar y Recibir a la Vez](#enviar-y-recibir-a-la-vez)
    - [El Pin CS](#el-pin-cs)
    - [Los Modos SPI](#los-modos-spi)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del SPI1](#2-configuración-del-spi1)
    - [3. Configuración del USART1 y del LED](#3-configuración-del-usart1-y-del-led)
    - [4. Generar el Código](#4-generar-el-código)
    - [5. Conexiones Físicas](#5-conexiones-físicas)
  - [Ejemplo: Loopback](#ejemplo-loopback)
    - [La Función `HAL_SPI_TransmitReceive`](#la-función-hal_spi_transmitreceive)
    - [Código del Loopback](#código-del-loopback)
    - [Resultado del Loopback](#resultado-del-loopback)
    - [Para Practicar](#para-practicar)
  - [Siguiente Paso: Leer un Dispositivo Real](#siguiente-paso-leer-un-dispositivo-real)
    - [Cambios en el Proyecto](#cambios-en-el-proyecto)
    - [Código de Lectura del ID](#código-de-lectura-del-id)
    - [Resultado de la Lectura](#resultado-de-la-lectura)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

La guía tiene dos partes:

1. **Loopback**: se unen con un cable la salida y la entrada de datos del STM32. Lo que se envía debe regresar idéntico. Sirve para comprobar la configuración sin depender de ningún módulo.
2. **Dispositivo real** (opcional): con unos pocos cambios, el mismo proyecto lee el identificador de una memoria flash **W25Q**.

**Antes de empezar** conviene haber completado:

- [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto, generar el código y cargarlo en la placa.
- [UART](/PerifericosBasicos/UART/README.md): los resultados se muestran en una terminal serie.

---

## Conceptos Básicos

### ¿Qué es SPI?

SPI (*Serial Peripheral Interface*) comunica un **maestro**, aquí el STM32, con uno o varios **esclavos** (memorias, pantallas, sensores...) usando cuatro líneas:

| Línea | Dirección | Función |
| --- | --- | --- |
| **SCK** | Maestro → esclavo | Reloj: marca el ritmo de la comunicación |
| **MOSI** | Maestro → esclavo | Datos que envía el maestro |
| **MISO** | Esclavo → maestro | Datos que envía el esclavo |
| **CS** | Maestro → esclavo | Selecciona con qué esclavo se habla |

Los nombres cambian según el fabricante: MOSI aparece también como `SDI`, `DI` o `SDA`; MISO, como `SDO` o `DO`; y CS, como `NSS`, `SS` o `CE`.

Comparado con [I2C](/PerifericosBasicos/I2C/README.md):

| Característica | SPI | I2C |
| --- | --- | --- |
| Cables | 3 compartidos + 1 CS por dispositivo | 2 para todos |
| Selección del dispositivo | Con su pin CS | Con su dirección |
| Velocidad habitual | Varios MHz | 100 o 400 kHz |
| Confirmación (ACK) | **No tiene** | Después de cada byte |
| Resistencias pull-up | No necesita | Obligatorias |

### Enviar y Recibir a la Vez

En SPI **cada byte enviado trae de vuelta otro byte**. Con cada pulso de reloj sale un bit por MOSI y entra otro por MISO:

```
           8 pulsos de SCK
MOSI  ──>  [ byte del maestro ]
MISO  <──  [ byte del esclavo ]
```

De aquí salen dos consecuencias:

- **Para leer hay que enviar algo.** Sólo el maestro genera el reloj, así que transmite bytes de relleno (*dummy*), normalmente `0xFF` o `0x00`, para que el esclavo pueda responder.
- **Mientras se envía un comando también se recibe**, aunque esos bytes no sirvan y haya que descartarlos.

### El Pin CS

Cada esclavo tiene su propio pin **CS**, activo en **nivel bajo**:

```
CS    ‾‾‾\_______________________/‾‾‾
SCK   _____/\/\/\/\____/\/\/\/\______
MOSI       [ comando ] [  dato  ]
```

1. El maestro baja CS: comienza la comunicación con ese esclavo.
2. Se transfieren todos los bytes del mensaje.
3. El maestro sube CS: termina el mensaje.

En la mayoría de los dispositivos, subir CS a mitad de un mensaje lo cancela. Con la HAL, lo habitual es manejar CS como una salida GPIO normal.

### Los Modos SPI

El maestro y el esclavo deben coincidir en dos ajustes del reloj:

- **CPOL**: nivel de SCK en reposo.
- **CPHA**: flanco del reloj en el que se lee cada bit, el primero o el segundo.

| Modo | `Clock Polarity (CPOL)` | `Clock Phase (CPHA)` |
| :---: | --- | --- |
| **0** | Low | 1 Edge |
| 1 | Low | 2 Edge |
| 2 | High | 1 Edge |
| 3 | High | 2 Edge |

El modo 0 es el más común, pero la hoja de datos del dispositivo tiene la última palabra.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **Convertidor TTL a USB**, para ver los resultados en una terminal serie.
- **1 cable** para unir `PA7` con `PA6`.
- Opcional, para la segunda parte: un módulo con memoria **W25Q** (W25Q32, W25Q64, W25Q128...).

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas.

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj a 100 MHz. En esta guía se llama `SPI_Loopback`.

### 2. Configuración del SPI1
- Acceda a `Pinout & Configuration` > `Connectivity` > `SPI1`.
- En `Mode`, seleccione `Full-Duplex Master`.
- En `Hardware NSS Signal`, conserve `Disable`.

En `Parameter Settings`, cambie sólo el `Prescaler`:

| Parámetro | Valor |
| --- | --- |
| `Frame Format` | Motorola |
| `Data Size` | 8 Bits |
| `First Bit` | MSB First |
| `Prescaler (for Baud Rate)` | **64** |
| `Clock Polarity (CPOL)` | Low |
| `Clock Phase (CPHA)` | 1 Edge |
| `CRC Calculation` | Disabled |
| `NSS Signal Type` | Software |

La velocidad es la del reloj del periférico dividida entre el `Prescaler`. El SPI1 usa el bus APB2:

```
100 MHz / 64 = 1.5625 Mbit/s
```

>[!Warning]
> Con el `Prescaler` predeterminado (2), el SPI1 funcionaría a 50 Mbit/s, demasiado para cables sueltos. Empiece despacio y suba la velocidad cuando todo funcione.

Se configurarán automáticamente los pines:
- `PA5`: SPI1_SCK
- `PA6`: SPI1_MISO
- `PA7`: SPI1_MOSI

Por último, en la pestaña `GPIO Settings` del SPI1, seleccione `PA6` y cambie `GPIO Pull-up/Pull-down` a **Pull-up**. SPI no lo necesita para funcionar, pero así una entrada desconectada se lee como `0xFF` en lugar de valores aleatorios, y el fallo es fácil de reconocer.

### 3. Configuración del USART1 y del LED
- Configure el `USART1` en modo `Asynchronous` a 115200 baudios, tal como se describe en la [guía de UART](/PerifericosBasicos/UART/README.md#2-configuración-del-usart1).
- Configure `PC13` como `GPIO_Output`. Es el LED integrado de la Black Pill y se enciende con **nivel bajo** (`GPIO_PIN_RESET`).

### 4. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

Después, copie [ANSII_Codes.h](/Librerias/ANSII_Codes/ANSII_Codes.h) en `Core/Inc`: basta con arrastrar el archivo a esa carpeta en el `Project Explorer`. Contiene los códigos de color para la terminal. En el proyecto de este repositorio ya está enlazado.

### 5. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| Desde | Hasta |
| --- | --- |
| `PA7` (MOSI) | `PA6` (MISO) |

| STM32F411 | TTL |
| --------- | --- |
| `PA9` TX  | RX  |
| `PA10` RX | TX  |
| `GND`     | GND |

`PA5` (SCK) queda sin conectar: el STM32 usa su reloj internamente.

---

## Ejemplo: Loopback

**Objetivo**: enviar 4 bytes por MOSI, recibirlos por MISO y comprobar que son iguales.

### La Función `HAL_SPI_TransmitReceive`

Envía y recibe al mismo tiempo, tal como funciona el bus:

```C
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData,
                                          uint8_t *pRxData, uint16_t Size, uint32_t Timeout);
```

| Parámetro | Descripción |
| --- | --- |
| `hspi` | Bus a utilizar |
| `pTxData` | Datos que se envían |
| `pRxData` | Dónde se guardan los datos recibidos |
| `Size` | Cantidad de bytes que se **intercambian**: se envían y se reciben los mismos |
| `Timeout` | Espera máxima, en milisegundos |

Es una función **bloqueante**: no regresa hasta terminar la transferencia o agotar el `Timeout`.

>[!Important]
> En SPI no hay ACK, así que `HAL_OK` sólo significa que el STM32 **terminó de generar el reloj**. La función devuelve `HAL_OK` aunque no haya nada conectado. La única forma de saber si la comunicación funciona es **comprobar los datos recibidos**.

### Código del Loopback

Todo el código se escribe en `Core/Src/main.c`, entre los comentarios `USER CODE BEGIN` y `USER CODE END`. Esos comentarios, `main()` y `while (1)` ya existen: pegue cada trozo en su sección, sin repetirlos. Lo que quede fuera **se borra** al volver a generar el código.

```C
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "ANSII_Codes.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define SPI_TIMEOUT_MS    100U    /* Espera máxima por transferencia */
#define TEST_PERIOD_MS    1000U   /* Pausa entre pruebas */
/* USER CODE END PD */

/* USER CODE BEGIN PFP */
static bool SPI_Loopback(uint8_t counter);
static void PrintBytes(const char *label, const uint8_t *data, size_t len);
/* USER CODE END PFP */

int main(void)
{
  /* ... inicialización generada por CubeMX ... */

  /* USER CODE BEGIN 2 */
  uint8_t counter = 0;

  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
      "=== Loopback SPI1 (PA7 MOSI -> PA6 MISO) ===" COLOR_RESET "\r\n\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    bool ok = SPI_Loopback(counter++);

    /* LED encendido (nivel bajo) mientras la prueba sea correcta */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, ok ? GPIO_PIN_RESET : GPIO_PIN_SET);

    HAL_Delay(TEST_PERIOD_MS);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */

/**
 * @brief Redirige printf al USART1.
 */
int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
  return ch;
}

/**
 * @brief Envía 4 bytes y comprueba que regresan iguales.
 * @param counter Cambia en cada prueba, para distinguir datos nuevos de los anteriores.
 * @retval true si lo recibido coincide con lo enviado.
 */
static bool SPI_Loopback(uint8_t counter)
{
  uint8_t tx[] = { 0x55, 0xAA, 0x0F, counter };   /* 0x55 y 0xAA alternan unos y ceros */
  uint8_t rx[sizeof(tx)] = { 0 };

  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), SPI_TIMEOUT_MS);
  if (status != HAL_OK)
  {
    printf(COLOR_RED "ERROR: fallo del SPI (estado %d)." COLOR_RESET "\r\n", (int)status);
    return false;
  }

  PrintBytes("TX:", tx, sizeof(tx));
  PrintBytes(" | RX:", rx, sizeof(rx));

  /* HAL_OK no garantiza que los datos sean correctos: hay que compararlos */
  bool ok = (memcmp(tx, rx, sizeof(tx)) == 0);
  printf(" | %s" COLOR_RESET "\r\n", ok ? COLOR_GREEN "OK" : COLOR_RED "ERROR: no coinciden");

  return ok;
}

/**
 * @brief Muestra una etiqueta seguida de los bytes en hexadecimal.
 */
static void PrintBytes(const char *label, const uint8_t *data, size_t len)
{
  printf("%s", label);
  for (size_t i = 0; i < len; i++)
  {
    printf(" %02X", data[i]);
  }
}

/* USER CODE END 4 */
```

### Resultado del Loopback

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa) y abra una terminal serie a **115200 baudios, 8N1**. Con el cable puesto, el LED permanece encendido y se muestra:

```
=== Loopback SPI1 (PA7 MOSI -> PA6 MISO) ===

TX: 55 AA 0F 00 | RX: 55 AA 0F 00 | OK
TX: 55 AA 0F 01 | RX: 55 AA 0F 01 | OK
TX: 55 AA 0F 02 | RX: 55 AA 0F 02 | OK
```

Si retira el cable, la pull-up mantiene MISO en alto y todos los bits se leen como 1:

```
TX: 55 AA 0F 03 | RX: FF FF FF FF | ERROR: no coinciden
```

Observe que aparece `no coinciden` y no `fallo del SPI`: la HAL devolvió `HAL_OK` aun sin nada conectado.

### Para Practicar

1. Con el programa en marcha, conecte `PA6` a GND en lugar de a `PA7`. ¿Qué bytes espera recibir? **Retire antes el cable de `PA7`**: es una salida y no debe unirse a GND.
2. Cambie los datos de `tx` y añada más bytes. El resto del código se adapta solo, gracias a `sizeof`.
3. Cambie `CPOL` y `CPHA` en STM32CubeMX. El loopback seguirá funcionando, porque el STM32 siempre coincide consigo mismo. Por eso esta prueba **no** confirma que el modo sea el correcto para otro dispositivo.

---

## Siguiente Paso: Leer un Dispositivo Real

El loopback comprueba el SPI del STM32, pero no usa CS. Con una memoria **W25Q** se ve una comunicación completa: el maestro la selecciona, envía el comando `0x9F` (*JEDEC ID*) y la memoria responde con 3 bytes que la identifican.

```
CS    ‾‾\_______________________________________/‾‾
MOSI     [  9F   ] [  FF   ] [  FF   ] [  FF   ]
MISO     [   -   ] [  EF   ] [  40   ] [  17   ]
          comando  fabricante   tipo    capacidad
```

El primer byte recibido se descarta: llegó mientras la memoria todavía leía el comando. Esta operación sólo lee, así que no modifica el contenido de la memoria.

### Cambios en el Proyecto

1. En STM32CubeMX, configure `PA4` como `GPIO_Output`. En `System Core` > `GPIO`, asígnele:
   - `GPIO output level`: **High**, para que la memoria arranque sin seleccionar.
   - `User Label`: `W25_CS`
2. Vuelva a generar el código.
3. **Retire el cable entre `PA7` y `PA6`** y conecte la memoria:

| STM32F411 | W25Q |
| --------- | --- |
| `PA4`     | CS  |
| `PA5` SCK | CLK |
| `PA6` MISO | DO |
| `PA7` MOSI | DI |
| `3.3V`    | VCC |
| `GND`     | GND |

>[!Warning]
> La W25Q funciona a **3.3 V**; no la conecte a 5 V. Si su módulo expone los pines `WP` y `HOLD`, conéctelos también a 3.3 V, salvo que ya incluya resistencias pull-up.

>[!Important]
> A diferencia de UART, en SPI los cables **no se cruzan**: MOSI va con la entrada de datos del dispositivo (`DI`) y MISO con su salida (`DO`).

### Código de Lectura del ID

Añada la definición y el prototipo a sus secciones (`PD` y `PFP`), y la función a `USER CODE BEGIN 4`:

```C
#define W25_CMD_JEDEC_ID  0x9FU
```

```C
static HAL_StatusTypeDef W25_ReadID(uint8_t id[3]);
```

```C
/**
 * @brief Lee el JEDEC ID: fabricante, tipo de memoria y capacidad.
 */
static HAL_StatusTypeDef W25_ReadID(uint8_t id[3])
{
  uint8_t tx[4] = { W25_CMD_JEDEC_ID, 0xFF, 0xFF, 0xFF };   /* Comando + 3 bytes de relleno */
  uint8_t rx[4] = { 0 };

  HAL_GPIO_WritePin(W25_CS_GPIO_Port, W25_CS_Pin, GPIO_PIN_RESET);   /* Seleccionar */
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(W25_CS_GPIO_Port, W25_CS_Pin, GPIO_PIN_SET);     /* Liberar, incluso si falló */

  memcpy(id, &rx[1], 3);   /* rx[0] llegó durante el comando: se descarta */
  return status;
}
```

En el `while (1)`, sustituya la línea `bool ok = SPI_Loopback(counter++);` por:

```C
uint8_t id[3];
HAL_StatusTypeDef status = W25_ReadID(id);

/* Sin memoria, MISO no cambia: se lee todo 0xFF o todo 0x00 */
bool ok = (status == HAL_OK) && (id[0] != 0xFF) && (id[0] != 0x00);

PrintBytes("JEDEC ID:", id, sizeof(id));
printf(" | %s" COLOR_RESET "\r\n", ok ? COLOR_GREEN "OK" : COLOR_RED "ERROR: sin respuesta");
```

Elimine también `counter` y `SPI_Loopback`, con su prototipo: ya no se usan y el compilador mostraría advertencias.

### Resultado de la Lectura

Por ejemplo, con una W25Q64:

```
JEDEC ID: EF 40 17 | OK
```

| Byte | Significado | Valores habituales |
| --- | --- | --- |
| 1 | Fabricante | `EF`: Winbond |
| 2 | Tipo de memoria | `40` en muchas W25Q; cambia según la variante |
| 3 | Capacidad | `16`: W25Q32, `17`: W25Q64, `18`: W25Q128 |

Muchos dispositivos SPI siguen este mismo esquema: bajar CS, enviar un comando o número de registro, intercambiar los datos y subir CS. Para leer, escribir y borrar la memoria, use la [librería W25Q](/Librerias/W25Q/) del repositorio.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| La terminal no muestra nada, o muestra caracteres extraños | Configuración del puerto serie | 115200 baudios, TX/RX cruzados y GND común |
| Loopback: `RX: FF FF FF FF` | MISO desconectado | Cable entre `PA7` y `PA6` |
| Loopback: `RX: 00 00 00 00` | MISO unido a GND | Que el cable no esté en otro pin |
| Algunos bytes no coinciden, o cambian entre lecturas | Velocidad excesiva o cables largos | Aumentar el `Prescaler`, acortar los cables y revisar GND |
| `fallo del SPI (estado 1)`, `2` o `3` | La HAL no completó la transferencia: `HAL_ERROR`, `HAL_BUSY` o `HAL_TIMEOUT` | Configuración del SPI1 y que `MX_SPI1_Init` se ejecute antes |
| W25Q: `FF FF FF` o `00 00 00` | La memoria no responde | VCC, GND, CS en `PA4` y que MOSI y MISO no estén intercambiados |
| W25Q: responde, pero con un ID sin sentido | Modo SPI incorrecto o señal deficiente | CPOL `Low` y CPHA `1 Edge`; aumentar el `Prescaler` |

---

## Consideraciones Importantes

- **Compruebe los datos, no sólo el `HAL_OK`.** Al empezar con un dispositivo nuevo, lea primero su registro de identificación, si lo tiene.
- **Un pin CS por dispositivo**, y sólo uno en nivel bajo a la vez. Los demás deben permanecer en alto para no interferir en MISO.
- **Un mensaje completo por cada bajada de CS.** Si lo divide en varias llamadas a la HAL, mantenga CS en bajo hasta la última.
- **Consulte la velocidad máxima y el modo** en la hoja de datos de cada dispositivo.
- **`HAL_SPI_Transmit`** es suficiente cuando la respuesta no importa, por ejemplo al enviar datos a una pantalla.
- **`HAL_SPI_Receive`** también envía datos mientras lee: en esta configuración transmite el contenido previo del buffer de recepción. Si el dispositivo exige un relleno concreto, use `HAL_SPI_TransmitReceive`.
- Para transferencias largas existen las versiones no bloqueantes, `HAL_SPI_TransmitReceive_IT` y `HAL_SPI_TransmitReceive_DMA`. En ellas, CS se sube en el callback, **no** justo después de la llamada.

---

## Estructura del Directorio

```
SPI/
├── README.md
└── SPI_Loopback/    # Envío y recepción con MOSI y MISO unidos
```

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
