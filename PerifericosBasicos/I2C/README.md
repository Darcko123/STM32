# Comunicación I2C en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![I2C](https://img.shields.io/badge/Protocol-I2C-yellow)](https://es.wikipedia.org/wiki/I%C2%B2C)

Guía para aprender a usar el bus **I2C** en un **STM32** desde cero, con **STM32CubeIDE** y las funciones HAL. No se usan librerías de sensores: el objetivo es entender qué hacen por dentro.

---

## Índice

- [Comunicación I2C en STM32](#comunicación-i2c-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es I2C?](#qué-es-i2c)
    - [Una Transferencia Paso a Paso](#una-transferencia-paso-a-paso)
    - [La Dirección del Dispositivo](#la-dirección-del-dispositivo)
    - [ACK y NACK](#ack-y-nack)
    - [Resistencias Pull-Up](#resistencias-pull-up)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del I2C1](#2-configuración-del-i2c1)
    - [3. Configuración del USART1](#3-configuración-del-usart1)
    - [4. Configuración del LED](#4-configuración-del-led)
    - [5. Generar el Código](#5-generar-el-código)
    - [6. Conexiones Físicas](#6-conexiones-físicas)
    - [7. Dónde Colocar el Código](#7-dónde-colocar-el-código)
    - [8. Usar `printf` por el Puerto Serie](#8-usar-printf-por-el-puerto-serie)
    - [9. Cargar y Ver los Resultados](#9-cargar-y-ver-los-resultados)
  - [Ejemplo 1: Escáner del Bus](#ejemplo-1-escáner-del-bus)
    - [Cómo Funciona el Escáner](#cómo-funciona-el-escáner)
    - [La Función `HAL_I2C_IsDeviceReady`](#la-función-hal_i2c_isdeviceready)
    - [Código del Escáner](#código-del-escáner)
    - [Resultado del Escáner](#resultado-del-escáner)
    - [Direcciones de Dispositivos Comunes](#direcciones-de-dispositivos-comunes)
    - [Para Practicar con el Escáner](#para-practicar-con-el-escáner)
  - [Ejemplo 2: Leer y Escribir Registros (Polling)](#ejemplo-2-leer-y-escribir-registros-polling)
    - [¿Qué es un Registro?](#qué-es-un-registro)
    - [Las Funciones `HAL_I2C_Mem_Read` y `HAL_I2C_Mem_Write`](#las-funciones-hal_i2c_mem_read-y-hal_i2c_mem_write)
    - [Código del Ejemplo con Polling](#código-del-ejemplo-con-polling)
      - [Leer el Registro de Estado](#leer-el-registro-de-estado)
      - [Poner el Reloj en Hora](#poner-el-reloj-en-hora)
      - [Leer la Fecha, la Hora y la Temperatura](#leer-la-fecha-la-hora-y-la-temperatura)
      - [Interpretar los Bytes Leídos](#interpretar-los-bytes-leídos)
      - [Tratar los Errores](#tratar-los-errores)
    - [Resultado con Polling](#resultado-con-polling)
    - [Para Practicar con los Registros](#para-practicar-con-los-registros)
    - [Para Profundizar](#para-profundizar)
      - [Qué Ocurre en el Bus](#qué-ocurre-en-el-bus)
      - [`Mem_Read`/`Mem_Write` frente a `Transmit`/`Receive`](#mem_readmem_write-frente-a-transmitreceive)
      - [Causas de un Error](#causas-de-un-error)
  - [Ejemplo 3: Leer sin Bloquear (Interrupciones)](#ejemplo-3-leer-sin-bloquear-interrupciones)
    - [¿Por Qué Usar Interrupciones?](#por-qué-usar-interrupciones)
    - [Paso 1: Habilitar las Interrupciones](#paso-1-habilitar-las-interrupciones)
    - [Paso 2: Conocer la Función y sus Callbacks](#paso-2-conocer-la-función-y-sus-callbacks)
    - [Paso 3: Preparar el MPU6050](#paso-3-preparar-el-mpu6050)
      - [Identificar el Sensor](#identificar-el-sensor)
      - [Despertar y Configurar el Sensor](#despertar-y-configurar-el-sensor)
      - [Convertir las Mediciones](#convertir-las-mediciones)
    - [Paso 4: Escribir el Código](#paso-4-escribir-el-código)
    - [Resultado con Interrupciones](#resultado-con-interrupciones)
    - [Reglas para No Equivocarse](#reglas-para-no-equivocarse)
    - [Para Practicar con las Interrupciones](#para-practicar-con-las-interrupciones)
    - [¿Polling o Interrupciones?](#polling-o-interrupciones)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

La guía avanza con tres ejemplos. Cada uno se apoya en el anterior, así que se recomienda seguirlos en orden:

| Orden | Proyecto | Pregunta que responde | Qué necesita |
| :---: | --- | --- | --- |
| 1 | `I2C_Scanner` | ¿Qué dispositivos hay conectados y en qué dirección? | Cualquier dispositivo I2C |
| 2 | `I2C_Mem_Polling` | ¿Cómo leo y configuro un dispositivo? | DS3231 |
| 3 | `I2C_Mem_IT` | ¿Cómo leo un sensor sin detener el resto del programa? | MPU6050 |

El **DS3231** es un reloj de tiempo real (RTC): mantiene la fecha y la hora con una pila aunque la placa se apague. El **MPU6050** es un sensor que mide aceleración, giro y temperatura. Lo aprendido con ellos sirve para casi cualquier otro dispositivo I2C.

**Antes de empezar** conviene haber completado:

- [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto, generar el código y cargarlo en la placa.
- [UART](/PerifericosBasicos/UART/README.md): los tres ejemplos muestran sus resultados en una terminal serie.

---

## Conceptos Básicos

### ¿Qué es I2C?

I2C (*Inter-Integrated Circuit*) es una forma de comunicar varios chips usando sólo **dos cables**:

- **SCL**: el reloj, que marca el ritmo de la comunicación.
- **SDA**: los datos, que viajan bit a bit al ritmo de SCL.

Todos los dispositivos se conectan a los mismos dos cables:

```
              3.3 V    3.3 V
                |        |
             4.7 kΩ   4.7 kΩ           Resistencias pull-up
                |        |
  STM32   SCL --+--------|-----+------------+----
(maestro)                |     |            |
          SDA -----------+-----|--+---------|--+-
                               |  |         |  |
                             MPU6050      SSD1306
                              0x68         0x3C
```

El **maestro**, aquí el STM32, decide cuándo se habla y con quién. Los demás dispositivos, los **esclavos**, sólo responden cuando el maestro los llama por su **dirección**.

### Una Transferencia Paso a Paso

Una comunicación I2C se parece a una llamada telefónica:

| Paso | En una llamada | En el bus |
| --- | --- | --- |
| 1 | Se descuelga el teléfono | El maestro genera la condición de **START** |
| 2 | Se marca un número | Envía la **dirección** e indica si quiere escribir o leer |
| 3 | Alguien contesta | El dispositivo con esa dirección responde con un **ACK** |
| 4 | Se conversa | Se transmiten los **datos**, byte a byte |
| 5 | Se cuelga | El maestro genera la condición de **STOP** y el bus queda libre |

La HAL realiza todos estos pasos por usted. Conocerlos ayuda a entender qué falla cuando algo no funciona.

### La Dirección del Dispositivo

Cada dispositivo tiene una dirección de **7 bits**, indicada en su hoja de datos. La del DS3231 es `0x68` (el prefijo `0x` indica un número hexadecimal).

En el bus se envían siempre bytes completos, de 8 bits. El bit que sobra, el último, indica la operación: `0` para escribir y `1` para leer. Se le llama **bit R/W**.

Las funciones de la HAL esperan que la dirección ya deje libre ese último bit. Para ello se **desplaza un lugar a la izquierda** con `<< 1`:

```
0x68       =    110 1000      Dirección de 7 bits (hoja de datos)
0x68 << 1  =   1101 0000      Lo que espera la HAL: 0xD0
                       ^
                       bit R/W: lo rellena la HAL
```

```C
HAL_I2C_IsDeviceReady(&hi2c1, 0x68 << 1, 2, 10);   /* Correcto: 0xD0 */
HAL_I2C_IsDeviceReady(&hi2c1, 0x68, 2, 10);        /* Incorrecto: consulta la dirección 0x34 */
```

>[!Warning]
> Olvidar el `<< 1` es uno de los errores más comunes. Algunas librerías ya definen la dirección desplazada: compruébelo antes de desplazarla de nuevo.

### ACK y NACK

Después de cada byte, quien lo recibe confirma que llegó:

- **ACK**: «recibido». El receptor lleva SDA a nivel bajo durante un pulso de reloj.
- **NACK**: nadie llevó la línea a nivel bajo. Si ocurre tras enviar una dirección, significa que **ningún dispositivo la reconoció**.

El primer ejemplo se basa en esto: llama a cada dirección y anota cuáles responden.

### Resistencias Pull-Up

Los dispositivos I2C sólo pueden llevar las líneas a **nivel bajo** (0 V); ninguno las lleva a nivel alto. De eso se encargan las **resistencias pull-up**, conectadas entre cada línea y 3.3 V. **Sin ellas el bus no funciona.**

- Un valor típico es **4.7 kΩ**: una resistencia para SCL y otra para SDA.
- Muchos módulos comerciales ya las incluyen. Revise el esquema del suyo.
- Estos proyectos no activan las pull-up internas del STM32 (los pines usan `GPIO_NOPULL`), así que deben estar en el módulo o en la protoboard.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **Convertidor TTL a USB**, para ver los resultados en una terminal serie.
- **Un dispositivo I2C**. Para el escáner sirve cualquiera (sensor, pantalla OLED, RTC...); el ejemplo 2 requiere un **DS3231** y el ejemplo 3, un **MPU6050**.
- **2 resistencias de 4.7 kΩ**, si el módulo no incluye pull-ups.
- Protoboard y cables.

---

## Preparación del Proyecto

Los tres ejemplos comparten esta configuración. Puede importar los proyectos ya creados o seguir estos pasos para crear uno desde cero.

| Ejemplo | I2C1 | USART1 | `PC13` como salida | Interrupciones del I2C1 |
| --- | :---: | :---: | :---: | :---: |
| `I2C_Scanner` | ✅ | ✅ | ✅ | ❌ |
| `I2C_Mem_Polling` | ✅ | ✅ | ✅ | ❌ |
| `I2C_Mem_IT` | ✅ | ✅ | ✅ | ✅ [Ver cómo](#paso-1-habilitar-las-interrupciones) |

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md) para crear un nuevo proyecto para el `STM32F411CEU6`.

### 2. Configuración del I2C1
- Acceda a `Pinout & Configuration` > `Connectivity` > `I2C1`.
- En `I2C`, cambie de `Disable` a `I2C`.

Conserve los parámetros predeterminados:

- `I2C Speed Mode`: Standard Mode
- `I2C Clock Speed (Hz)`: 100000
- `Primary Address Length selection`: 7-bit

Se configurarán automáticamente los pines:
- `PB6`: I2C1_SCL
- `PB7`: I2C1_SDA

### 3. Configuración del USART1
Configure el `USART1` en modo `Asynchronous` a 115200 baudios, tal como se describe en la [guía de UART](/PerifericosBasicos/UART/README.md#2-configuración-del-usart1).

### 4. Configuración del LED
Configure `PC13` como `GPIO_Output`. Es el LED integrado de la Black Pill y se enciende con **nivel bajo** (`GPIO_PIN_RESET`).

### 5. Generar el Código
Haga clic en el icono de la llave amarilla para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 6. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| STM32F411 | Dispositivo I2C |
| --------- | --------------- |
| `PB6`     | SCL             |
| `PB7`     | SDA             |
| `3.3V`    | VCC             |
| `GND`     | GND             |

| STM32F411 | TTL |
| --------- | --- |
| `PA9` TX  | RX  |
| `PA10` RX | TX  |
| `GND`     | GND |

>[!Important]
> En I2C los cables **no se cruzan**: SCL va con SCL y SDA con SDA. En UART sí: el TX de un lado va al RX del otro.

- **DS3231** (ejemplo 2): bastan esas cuatro conexiones. Ponga la pila en el módulo para que conserve la hora.
- **MPU6050** (ejemplo 3): conecte además `AD0` a GND. Ese pin elige la dirección: `0x68` con GND, `0x69` con 3.3 V.

>[!Warning]
> Alimente el módulo DS3231 a **3.3 V**, no a 5 V. Muchos módulos, como el ZS-042, incluyen un circuito que carga la pila: con 5 V intentaría cargar una CR2032, que **no es recargable**.

### 7. Dónde Colocar el Código

Todo el código se escribe en `Core/Src/main.c`, entre los comentarios `USER CODE BEGIN` y `USER CODE END`. Lo que quede fuera **se borra** al volver a generar el código.

| Bloque de código | Sección de `main.c` |
| --- | --- |
| `#include` | `USER CODE BEGIN Includes` |
| `typedef` | `USER CODE BEGIN PTD` |
| `#define` | `USER CODE BEGIN PD` |
| Variables globales | `USER CODE BEGIN PV` |
| Prototipos de funciones | `USER CODE BEGIN PFP` |
| Lo que va antes del `while (1)` | `USER CODE BEGIN 2` |
| Contenido del `while (1)` | `USER CODE BEGIN 3` |
| Funciones | `USER CODE BEGIN 4` |

Los tres ejemplos usan `ANSII_Codes.h`, un archivo con los códigos de color para la terminal:

- En los proyectos de este repositorio ya está enlazado desde [Librerias/ANSII_Codes](/Librerias/ANSII_Codes/). No mueva la carpeta del ejemplo fuera del repositorio, o el enlace dejará de funcionar.
- Si crea el proyecto desde cero, copie el archivo en `Core/Inc`.

### 8. Usar `printf` por el Puerto Serie

En un microcontrolador, `printf` no sabe adónde enviar el texto. Con esta función, que también comparten los tres ejemplos, cada carácter sale por el USART1:

```C
int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart1, &c, 1, HAL_MAX_DELAY);
  return ch;
}
```

### 9. Cargar y Ver los Resultados

1. Compile y [cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa).
2. Abra una terminal serie (por ejemplo, PuTTY) en el puerto del convertidor TTL, a **115200 baudios, 8N1**.
3. Pulse el botón de reset de la placa para ver los mensajes desde el principio.

---

## Ejemplo 1: Escáner del Bus

**Objetivo**: descubrir qué dispositivos están conectados y cuál es su dirección. Es lo primero que conviene hacer con cualquier módulo nuevo: si el escáner no lo encuentra, ningún otro código podrá usarlo.

### Cómo Funciona el Escáner

El programa llama a todas las direcciones, una por una, y anota cuáles responden:

```
¿Hay alguien en 0x08?  ->  NACK, nadie
¿Hay alguien en 0x09?  ->  NACK, nadie
...
¿Hay alguien en 0x68?  ->  ACK, encontrado
```

Se prueban de `0x08` a `0x77`. El resto de las direcciones están reservadas por el estándar I2C.

### La Función `HAL_I2C_IsDeviceReady`

Es la que hace la pregunta «¿hay alguien ahí?». No lee ni modifica datos del dispositivo:

```C
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint16_t DevAddress,
                                        uint32_t Trials, uint32_t Timeout);
```

| Parámetro | Qué es | En el ejemplo |
| --- | --- | --- |
| `hi2c` | El bus que se va a usar | `&hi2c1` en la llamada a `I2C_Scan` |
| `DevAddress` | Dirección desplazada | `addr << 1` |
| `Trials` | Número de intentos | `2` |
| `Timeout` | Espera máxima, en milisegundos | `10` |

Como casi todas las funciones de la HAL, devuelve un resultado que indica cómo fue la operación:

| Resultado | Significado en el escáner |
| --- | --- |
| `HAL_OK` | Un dispositivo respondió |
| `HAL_ERROR` | Nadie respondió en esa dirección. Es lo normal en la mayoría de ellas |
| `HAL_BUSY` | El bus está ocupado: por ejemplo, SDA o SCL se quedó en nivel bajo |
| `HAL_TIMEOUT` | Ni siquiera se pudo iniciar la comunicación |

Los dos últimos no hablan de una dirección, sino de un **problema del bus**: suele ser el cableado o las pull-ups.

### Código del Escáner

**Includes y definiciones**

```C
#include <stdio.h>
#include "ANSII_Codes.h"

#define I2C_ADDR_MIN      0x08U   /* 0x00-0x07 y 0x78-0x7F están reservadas por el estándar */
#define I2C_ADDR_MAX      0x77U
#define SCAN_TRIALS       2U      /* Intentos por dirección */
#define SCAN_TIMEOUT_MS   10U     /* Espera máxima por intento */
#define SCAN_PERIOD_MS    5000U   /* Pausa entre escaneos */
```

**Prototipos**

```C
static int I2C_Scan(I2C_HandleTypeDef *hi2c);
static void I2C_BusFault(I2C_HandleTypeDef *hi2c);
```

**Bucle principal**

Escanea el bus, enciende el LED si encontró algo y espera 5 segundos:

```C
while (1)
{
  printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
      "=== Escaner I2C1 (PB6 SCL, PB7 SDA) ===" COLOR_RESET "\r\n\r\n");

  int found = I2C_Scan(&hi2c1);

  /* LED encendido (nivel bajo) si respondió al menos un dispositivo */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, (found > 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);

  HAL_Delay(SCAN_PERIOD_MS);
}
```

**Escaneo del bus**

La parte esencial es el `for` y la llamada a `HAL_I2C_IsDeviceReady`. El resto da formato a la tabla. La función devuelve cuántos dispositivos encontró, o `-1` si el bus falló.

```C
static int I2C_Scan(I2C_HandleTypeDef *hi2c)
{
  if (hi2c == NULL)
  {
    return -1;
  }

  uint8_t found[I2C_ADDR_MAX - I2C_ADDR_MIN + 1U];
  int count = 0;

  printf("     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F");

  for (uint8_t addr = 0x00; addr <= 0x7F; addr++)
  {
    if ((addr % 16U) == 0U)
    {
      printf("\r\n%02X: ", addr);
    }

    if ((addr < I2C_ADDR_MIN) || (addr > I2C_ADDR_MAX))
    {
      printf("   ");   /* Dirección reservada: no se prueba */
      continue;
    }

    /* La HAL espera la dirección de 7 bits desplazada a la izquierda: el bit 0
     * lo ocupa el bit de lectura/escritura (R/W). */
    HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(hi2c, (uint16_t)(addr << 1),
        SCAN_TRIALS, SCAN_TIMEOUT_MS);

    if (status == HAL_OK)
    {
      printf(COLOR_GREEN "%02X " COLOR_RESET, addr);
      found[count++] = addr;
    }
    else if (status == HAL_ERROR)
    {
      printf("-- ");   /* Sin ACK: no hay ningún dispositivo en esta dirección */
    }
    else
    {
      /* HAL_BUSY o HAL_TIMEOUT: el problema es del bus, no de la dirección */
      I2C_BusFault(hi2c);
      return -1;
    }
  }

  printf("\r\n\r\n");

  if (count == 0)
  {
    printf(COLOR_YELLOW "No se encontraron dispositivos. Revise alimentacion, GND y SCL/SDA."
        COLOR_RESET "\r\n");
    return 0;
  }

  printf("Dispositivos encontrados: %d\r\n", count);
  for (int i = 0; i < count; i++)
  {
    printf("  7 bits: " COLOR_GREEN "0x%02X" COLOR_RESET "  ->  HAL (<< 1): 0x%02X\r\n",
        found[i], found[i] << 1);
  }

  return count;
}
```

**Fallo del bus**

Si el problema es del bus, no tiene sentido probar más direcciones. Esta función muestra el nivel de las dos líneas, que en reposo deben valer 1, y reinicia el I2C para que el siguiente escaneo empiece limpio:

```C
static void I2C_BusFault(I2C_HandleTypeDef *hi2c)
{
  printf("\r\n\r\n" COLOR_RED "ERROR: bus I2C no disponible." COLOR_RESET "\r\n");

  /* El handle no guarda los pines, así que sólo se leen los del I2C1. El nivel
   * se puede leer aunque el pin esté en función alternativa. */
  if (hi2c->Instance == I2C1)
  {
    printf("SCL=%d, SDA=%d (en reposo ambas deben valer 1)\r\n",
        (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6),
        (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7));
  }

  printf("Revise pull-ups, cableado y cortocircuitos.\r\n");

  /* El flag BUSY puede quedarse activo aunque el bus se libere: se reinicia el
   * periférico para que el siguiente escaneo empiece limpio. DeInit conserva
   * hi2c->Init, por lo que se recupera la misma configuración de CubeMX. */
  HAL_I2C_DeInit(hi2c);
  if (HAL_I2C_Init(hi2c) != HAL_OK)
  {
    Error_Handler();
  }
}
```

### Resultado del Escáner

Por ejemplo, con una pantalla SSD1306 y un MPU6050 conectados:

```
=== Escaner I2C1 (PB6 SCL, PB7 SDA) ===

     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F
00:                         -- -- -- -- -- -- -- --
10: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
20: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
30: -- -- -- -- -- -- -- -- -- -- -- -- 3C -- -- --
40: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
50: -- -- -- -- -- -- -- -- -- -- -- -- -- -- -- --
60: -- -- -- -- -- -- -- -- 68 -- -- -- -- -- -- --
70: -- -- -- -- -- -- -- --

Dispositivos encontrados: 2
  7 bits: 0x3C  ->  HAL (<< 1): 0x78
  7 bits: 0x68  ->  HAL (<< 1): 0xD0
```

**Cómo leer la tabla**: cada fila indica el primer dígito de la dirección y cada columna, el segundo. El dispositivo de la fila `60` y la columna `8` está en `0x68`. Los guiones son direcciones donde nadie respondió.

¿No aparece su dispositivo? Consulte la [solución de problemas](#solución-de-problemas).

### Direcciones de Dispositivos Comunes

Estos son algunos dispositivos con [librería en este repositorio](/README.md#librerías-disponibles):

| Dispositivo | Dirección (7 bits) |
| --- | --- |
| LIS3DH | `0x18` / `0x19` |
| PN7160 | `0x28` a `0x2B` |
| AHT10 | `0x38` |
| SSD1306 | `0x3C` / `0x3D` |
| Si7021 | `0x40` |
| PCA9685 | `0x40` a `0x7F`, según `A0`-`A5`. Por defecto responde además en `0x70` (All Call) |
| DS3231 | `0x68` (muchos módulos añaden una EEPROM, normalmente en `0x57`) |
| MPU6050 | `0x68` / `0x69` |
| BMP280, BME688 | `0x76` / `0x77` |

>[!Warning]
> Dos dispositivos con la misma dirección no pueden compartir el bus. Por ejemplo, para usar un MPU6050 junto a un DS3231, conecte `AD0` del MPU6050 a 3.3 V para que pase a `0x69`.

### Para Practicar con el Escáner

1. Si tiene un MPU6050, desconecte `AD0` de GND, conéctelo a 3.3 V y compruebe que pasa de `0x68` a `0x69`.
2. Conecte un segundo dispositivo a los mismos pines y búsquelo en la tabla.
3. Habilite el I2C2 en STM32CubeMX y escanéelo con `I2C_Scan(&hi2c2)`. Si falla, `I2C_BusFault` no mostrará los niveles de sus líneas, porque sólo conoce los pines del I2C1.

---

## Ejemplo 2: Leer y Escribir Registros (Polling)

**Objetivo**: comunicarse con un dispositivo de verdad. El programa comprueba si el reloj DS3231 está en hora, lo ajusta si hace falta y muestra la fecha, la hora y la temperatura cada segundo.

### ¿Qué es un Registro?

Un dispositivo guarda su información en **registros**: pequeñas casillas de memoria, normalmente de un byte, cada una con su número. Imagine una cajonera:

- La **dirección I2C** indica con qué cajonera se habla (`0x68`, el DS3231).
- El **número de registro** indica qué cajón abrir (`0x00`, los segundos).
- El **dato** es lo que hay dentro.

Algunos registros se **leen** para obtener datos y otros se **escriben** para configurar el dispositivo. La hoja de datos los describe todos. En este ejemplo se usan estos:

| Registro | Número | Para qué sirve |
| --- | --- | --- |
| Fecha y hora | `0x00` a `0x06` | Segundos, minutos, hora, día de la semana, día, mes y año |
| `STATUS` | `0x0F` | Estado. Su bit 7 (`OSF`) vale 1 si el reloj estuvo parado: la hora no es fiable |
| Temperatura | `0x11` y `0x12` | Parte entera y fracción |

### Las Funciones `HAL_I2C_Mem_Read` y `HAL_I2C_Mem_Write`

Leer un registro requiere sólo una llamada:

```C
uint8_t seconds = 0;
HAL_I2C_Mem_Read(&hi2c1, 0x68 << 1, 0x00, I2C_MEMADD_SIZE_8BIT, &seconds, 1, 100);
/* Si todo fue bien, ahora seconds contiene los segundos del reloj */
```

En palabras: «en el bus `hi2c1`, pide al dispositivo `0x68` el contenido del registro `0x00`, guarda **1** byte en `seconds` y espera como máximo 100 ms».

Para escribir se usa `HAL_I2C_Mem_Write`, con los mismos parámetros:

```C
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t DevAddress,
                                   uint16_t MemAddress, uint16_t MemAddSize,
                                   uint8_t *pData, uint16_t Size, uint32_t Timeout);

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t DevAddress,
                                    uint16_t MemAddress, uint16_t MemAddSize,
                                    uint8_t *pData, uint16_t Size, uint32_t Timeout);
```

| Parámetro | Descripción |
| --- | --- |
| `hi2c` | Bus a utilizar |
| `DevAddress` | Dirección del dispositivo, **desplazada** (`addr << 1`) |
| `MemAddress` | Número del registro, **sin desplazar** |
| `MemAddSize` | Tamaño del número de registro: `I2C_MEMADD_SIZE_8BIT` o `I2C_MEMADD_SIZE_16BIT` |
| `pData` | Dónde guardar lo leído, o de dónde tomar lo que se escribe |
| `Size` | Cantidad de bytes de datos |
| `Timeout` | Espera máxima, en milisegundos |

>[!Warning]
> `MemAddSize` es el tamaño del **número de registro**, no el de los datos. El DS3231 usa 8 bits, como la mayoría de los sensores. Algunas memorias EEPROM usan 16, como la AT24C32 que incluyen muchos módulos DS3231.

Estas funciones son **bloqueantes**: el programa se detiene en ellas hasta que termina la transferencia. A esta forma de trabajar se le llama *polling*.

### Código del Ejemplo con Polling

El programa sigue este orden:

```
Leer STATUS  ->  Si OSF vale 1, poner en hora  ->  Leer fecha, hora y temperatura cada segundo
     ^                                                               |
     +------------------------ si algo falla ------------------------+
```

**Includes y definiciones**

Dar nombre a los registros con `#define` hace el código mucho más fácil de leer. Antes de compilar, escriba la fecha y la hora actuales en las definiciones `INIT_`:

```C
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include "ANSII_Codes.h"

#define DS3231_ADDRESS      (0x68U << 1)   /* Fija: el DS3231 no tiene pines de dirección */

#define SECONDS_REG         0x00U          /* Primer registro de la fecha y la hora */
#define STATUS_REG          0x0FU
#define STATUS_OSF          (1U << 7)      /* Bit OSF: el reloj estuvo parado */
#define TEMP_MSB_REG        0x11U          /* Primer registro de la temperatura */

#define TIME_LEN            7U             /* s, min, h, día de la semana, día, mes, año */
#define TEMP_LEN            2U             /* Parte entera y fracción */
#define I2C_TIMEOUT_MS      100U           /* Espera máxima por transferencia */
#define SAMPLE_PERIOD_MS    1000U          /* Pausa entre lecturas */

/* Fecha y hora que se escriben si el reloj no está en hora */
#define FORCE_SET_TIME      0              /* 1: escribirlas siempre, en cada arranque */
#define INIT_YEAR           26U            /* 20xx */
#define INIT_MONTH          12U
#define INIT_DAY            30U
#define INIT_HOURS          12U            /* Formato de 24 horas */
#define INIT_MINUTES        0U
#define INIT_SECONDS        0U
```

**Prototipos**

```C
static HAL_StatusTypeDef DS3231_ReadStatus(uint8_t *value);
static HAL_StatusTypeDef DS3231_SetTime(void);
static HAL_StatusTypeDef DS3231_Configure(void);
static HAL_StatusTypeDef DS3231_ReadBurst(void);
static void DS3231_PrintBurst(const uint8_t *t, const uint8_t *temp);
static void I2C_ReportError(HAL_StatusTypeDef status);
```

**Bucle principal**

`ready` recuerda si el reloj ya se comprobó. Tras cualquier fallo vuelve a `false`, porque si el reloj se quedó sin alimentación pudo perder la hora:

```C
bool ready = false;   /* true cuando el reloj responde y está en hora */

printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
    "=== DS3231 por registros (I2C1, polling) ===" COLOR_RESET "\r\n\r\n");

while (1)
{
  HAL_StatusTypeDef status = HAL_OK;

  if (!ready) { status = DS3231_Configure(); }

  if (status == HAL_OK) { status = DS3231_ReadBurst(); }
  if (status != HAL_OK) { I2C_ReportError(status); }

  /* Si algo falla se comprueba de nuevo: el reloj pudo pararse */
  ready = (status == HAL_OK);

  /* LED encendido (nivel bajo) mientras las lecturas sean correctas */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, ready ? GPIO_PIN_RESET : GPIO_PIN_SET);

  HAL_Delay(SAMPLE_PERIOD_MS);
}
```

#### Leer el Registro de Estado

Un reloj recién comprado, o que se quedó sin pila, no sabe qué hora es. El DS3231 lo avisa con el bit `OSF` (*Oscillator Stop Flag*) del registro `STATUS`, así que es lo primero que se lee.

Con fines didácticos se lee **dos veces**, con dos métodos que [se comparan más adelante](#mem_readmem_write-frente-a-transmitreceive). En sus programas bastará con el primero.

```C
static HAL_StatusTypeDef DS3231_ReadStatus(uint8_t *value)
{
  uint8_t reg = STATUS_REG;

  /* Forma 1: Mem_Read envía el número de registro y lee su contenido */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("STATUS (Mem_Read):         0x%02X\r\n", *value);

  /* Forma 2: los mismos dos pasos, hechos a mano */
  status = HAL_I2C_Master_Transmit(&hi2c1, DS3231_ADDRESS, &reg, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  status = HAL_I2C_Master_Receive(&hi2c1, DS3231_ADDRESS, value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("STATUS (Transmit/Receive): 0x%02X\r\n", *value);

  return HAL_OK;
}
```

>[!Note]
> El DS3231 **no tiene un registro de identificación**, así que el programa no puede confirmar que sea él quien responde en `0x68`. Otros dispositivos sí lo tienen: en el [ejemplo 3](#identificar-el-sensor) se usa el del MPU6050.

#### Poner el Reloj en Hora

El DS3231 guarda cada número en **BCD** (*Binary-Coded Decimal*): los 4 bits altos contienen las decenas y los 4 bajos, las unidades.

```
42 en BCD      =  0100 0010  =  0x42      Decenas: 4, unidades: 2
42 en binario  =  0010 1010  =  0x2A      Así lo guarda normalmente el STM32
```

La ventaja es que en hexadecimal se lee directamente: `0x42` son 42 segundos. Para calcular con esos números hay que convertirlos:

```C
/* El DS3231 guarda la fecha y la hora en BCD: 42 se guarda como 0x42 */
static uint8_t DecToBcd(uint8_t dec)
{
  return (uint8_t)(((dec / 10U) << 4) | (dec % 10U));
}

static uint8_t BcdToDec(uint8_t bcd)
{
  return (uint8_t)((bcd >> 4) * 10U + (bcd & 0x0FU));
}
```

Los siete registros de la fecha y la hora son consecutivos, así que se escriben todos en una sola transferencia:

```C
static HAL_StatusTypeDef DS3231_SetTime(void)
{
  /* Escritura con Transmit: el primer byte del buffer es el número de registro.
   * Los demás van a los registros 0x00 a 0x06, uno detrás de otro. */
  uint8_t buf[1U + TIME_LEN] =
  {
    SECONDS_REG,
    DecToBcd(INIT_SECONDS),
    DecToBcd(INIT_MINUTES),
    DecToBcd(INIT_HOURS),     /* Bit 6 a 0: formato de 24 horas */
    1U,                       /* Día de la semana (1-7): no se usa en este ejemplo */
    DecToBcd(INIT_DAY),
    DecToBcd(INIT_MONTH),
    DecToBcd(INIT_YEAR)
  };

  return HAL_I2C_Master_Transmit(&hi2c1, DS3231_ADDRESS, buf, sizeof(buf), I2C_TIMEOUT_MS);
}
```

Después hay que poner a 0 el bit `OSF` **sin alterar los demás bits**. Se hace en tres pasos: leer, modificar y escribir.

```
before          =  1000 1000      OSF (bit 7) vale 1: el reloj estuvo parado
STATUS_OSF      =  1000 0000      1U << 7
~STATUS_OSF     =  0111 1111      ~ invierte todos los bits
before & ~...   =  0000 1000      & borra el bit 7 y conserva los demás
```

```C
static HAL_StatusTypeDef DS3231_Configure(void)
{
  uint8_t before, value;

  HAL_StatusTypeDef status = DS3231_ReadStatus(&before);
  if (status != HAL_OK) { return status; }

  if (((before & STATUS_OSF) == 0U) && (FORCE_SET_TIME == 0))
  {
    printf("El reloj ya estaba en hora: no se modifica.\r\n");
    return HAL_OK;
  }

  /* Primero la hora y después OSF: si algo falla en medio, OSF sigue en 1 y se
   * vuelve a intentar */
  status = DS3231_SetTime();
  if (status != HAL_OK) { return status; }

  /* Leer, modificar y escribir: sólo cambia el bit OSF */
  value = (uint8_t)(before & ~STATUS_OSF);
  status = HAL_I2C_Mem_Write(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  /* Releer para comprobar que el reloj aceptó el cambio */
  status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, STATUS_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("Hora inicial escrita. STATUS: 0x%02X -> 0x%02X\r\n", before, value);

  if ((value & STATUS_OSF) != 0U)
  {
    printf(COLOR_RED "ERROR: el oscilador del reloj sigue parado." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}
```

Si `OSF` ya valía 0, la hora no se toca. Gracias a la pila, el reloj sigue funcionando aunque la placa se apague, y el programa no debe retrasarlo en cada arranque.

>[!Important]
> Si el reloj ya funcionaba pero marca una hora equivocada, cambie `FORCE_SET_TIME` a `1`, cargue el programa, **devuélvalo a `0` y cárguelo de nuevo**. Si lo deja en `1`, el reloj volverá a la hora inicial en cada arranque.

#### Leer la Fecha, la Hora y la Temperatura

En lugar de pedir los registros uno a uno, se leen varios de una vez, en una **ráfaga**: se indica el primer registro y el DS3231 avanza solo al siguiente después de cada byte.

```C
static HAL_StatusTypeDef DS3231_ReadBurst(void)
{
  uint8_t t[TIME_LEN];
  uint8_t temp[TEMP_LEN];

  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, SECONDS_REG,
      I2C_MEMADD_SIZE_8BIT, t, TIME_LEN, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  status = HAL_I2C_Mem_Read(&hi2c1, DS3231_ADDRESS, TEMP_MSB_REG,
      I2C_MEMADD_SIZE_8BIT, temp, TEMP_LEN, I2C_TIMEOUT_MS);
  if (status == HAL_OK) { DS3231_PrintBurst(t, temp); }

  return status;
}
```

Así es más rápido y, además, todos los valores de una ráfaga pertenecen al mismo instante. En un reloj es imprescindible: si leyera la hora justo antes de las `13:00:00` y los minutos justo después, obtendría `12:00`, una hora de error.

>[!Note]
> No todos los dispositivos avanzan de registro automáticamente. En el LIS3DH, por ejemplo, hay que activar el bit 7 del número de registro (`reg | 0x80`). Consulte la hoja de datos.

#### Interpretar los Bytes Leídos

Algunos registros de la fecha y la hora guardan otros datos en los bits que sobran. Se quitan con una **máscara** antes de convertir:

| Byte | Contenido | Máscara | Qué se descarta |
| :---: | --- | :---: | --- |
| `t[0]`, `t[1]` | Segundos y minutos | - | - |
| `t[2]` | Hora | `0x3F` | Bit 6: modo de 12 o 24 horas |
| `t[3]` | Día de la semana (1-7) | - | No se usa en este ejemplo |
| `t[4]` | Día | - | - |
| `t[5]` | Mes | `0x1F` | Bit 7: cambio de siglo |
| `t[6]` | Año (00-99) | - | - |

La temperatura no está en BCD. El primer byte es la parte entera, **con signo**, y los dos bits altos del segundo son la fracción, en pasos de 0.25 °C:

```
Bytes recibidos:  0x18 y 0x40
Parte entera:     0x18            =  24
Fracción:         0x40 >> 6 = 1   ->  1 * 0.25 = 0.25
Temperatura:      24.25 °C
En el programa:   24 * 100 + 1 * 25  =  2425 centésimas
```

El programa trabaja en centésimas de grado para usar enteros, sin decimales:

```C
static void DS3231_PrintBurst(const uint8_t *t, const uint8_t *temp)
{
  /* Las máscaras quitan los bits que no son parte del número: el modo de 12/24
   * horas (bit 6 de la hora) y el cambio de siglo (bit 7 del mes) */
  printf("20%02u-%02u-%02u %02u:%02u:%02u | ",
      BcdToDec(t[6]), BcdToDec(t[5] & 0x1FU), BcdToDec(t[4]),
      BcdToDec(t[2] & 0x3FU), BcdToDec(t[1]), BcdToDec(t[0]));

  /* Parte entera con signo + 2 bits de fracción (0.25 C cada uno), en centésimas */
  int c = (int8_t)temp[0] * 100 + (temp[1] >> 6) * 25;
  printf("Temp %s%d.%02d C\r\n", (c < 0) ? "-" : "", abs(c) / 100, abs(c) % 100);
}
```

#### Tratar los Errores

`HAL_I2C_GetError` indica por qué falló la última operación. Si el reloj no respondió, basta con avisar y reintentar; si el problema es del bus, se reinicia el I2C:

```C
static void I2C_ReportError(HAL_StatusTypeDef status)
{
  uint32_t error = HAL_I2C_GetError(&hi2c1);

  if (status != HAL_BUSY)
  {
    if (error == HAL_I2C_ERROR_NONE)
    {
      return;   /* El bus funcionó: el motivo ya se mostró (oscilador parado) */
    }

    if (error == HAL_I2C_ERROR_AF)
    {
      printf(COLOR_RED "ERROR: el DS3231 no responde (NACK)." COLOR_RESET "\r\n");
      return;
    }
  }

  printf(COLOR_RED "ERROR: fallo del bus I2C (estado %d, error 0x%02lX)." COLOR_RESET "\r\n",
      (int)status, (unsigned long)error);

  /* Igual que en el escáner: se reinicia el periférico para el siguiente intento */
  HAL_I2C_DeInit(&hi2c1);
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
}
```

### Resultado con Polling

La primera vez verá algo parecido a esto:

```
=== DS3231 por registros (I2C1, polling) ===

STATUS (Mem_Read):         0x88
STATUS (Transmit/Receive): 0x88
Hora inicial escrita. STATUS: 0x88 -> 0x08
2026-12-30 12:00:00 | Temp 24.25 C
2026-12-30 12:00:01 | Temp 24.25 C
```

- **¿Por qué después aparece `El reloj ya estaba en hora`?** Si sólo resetea el STM32, el reloj sigue funcionando y `OSF` vale 0.
- **¿Por qué la temperatura tarda en cambiar?** El DS3231 sólo la mide cada 64 segundos. La usa para corregir su propio reloj, así que indica la temperatura del chip, no exactamente la del ambiente.
- **¿Por qué de vez en cuando se salta un segundo?** Cada vuelta dura 1 segundo de `HAL_Delay` más lo que tardan la lectura y el `printf`. El reloj no se equivoca: es el programa el que llega un poco más tarde cada vez.

### Para Practicar con los Registros

1. Con la pila puesta, desconecte la alimentación un minuto y vuelva a conectarla: el reloj debe seguir en hora. Repítalo sin la pila y observe `OSF`.
2. Quite el `<< 1` de `DS3231_ADDRESS` y observe el error. Así lo reconocerá cuando le ocurra sin querer.
3. Lea los registros `0x00` a `0x12` en una sola ráfaga de 19 bytes. La temperatura quedará en las posiciones 17 y 18 del buffer.

### Para Profundizar

Puede saltarse esta sección en una primera lectura.

#### Qué Ocurre en el Bus

```
S = START   Sr = START repetido   P = STOP   W/R = escritura/lectura

Escribir:       S [dirección+W] [registro] [dato] P
Leer:           S [dirección+W] [registro] Sr [dirección+R] [dato] P
Leer ráfaga:    S [dirección+W] [registro] Sr [dirección+R] [dato 0] [dato 1] ... [dato N] P
```

Leer tiene dos partes: primero se **escribe** el número de registro y después se **lee** su contenido. El **START repetido** permite pasar de una a otra sin liberar el bus.

#### `Mem_Read`/`Mem_Write` frente a `Transmit`/`Receive`

`HAL_I2C_Master_Transmit` y `HAL_I2C_Master_Receive` envían y reciben bytes sin saber nada de registros. Con ellas, el número de registro se envía a mano, como un byte más:

```C
/* Leer un registro */
HAL_I2C_Mem_Read(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100);

HAL_I2C_Master_Transmit(&hi2c1, addr, &reg, 1, 100);
HAL_I2C_Master_Receive(&hi2c1, addr, &value, 1, 100);

/* Escribir un registro */
HAL_I2C_Mem_Write(&hi2c1, addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100);

uint8_t buf[] = { reg, value };
HAL_I2C_Master_Transmit(&hi2c1, addr, buf, 2, 100);
```

| Característica | `Mem_Read` / `Mem_Write` | `Transmit` / `Receive` |
| --- | --- | --- |
| Número de registro | Es un parámetro | Primer byte del buffer |
| Llamadas para leer | Una | Dos |
| Entre escribir el registro y leerlo | START repetido: el bus no se libera | STOP y un nuevo START: el bus queda libre un instante |
| Recomendado para | Dispositivos con registros o memoria | Dispositivos con comandos o tramas propias |
| Librerías del repositorio | MPU6050, BMP280, BME688, LIS3DH, DS3231, PCA9685 | AHT10, Si7021, PN7160 |

Al **escribir**, ambas formas generan la misma secuencia en el bus. Al **leer** no: el DS3231 funciona con las dos, pero algunos dispositivos exigen el START repetido.

>[!Warning]
> Nunca escriba un registro con dos llamadas a `Transmit`, una para el número y otra para el valor. Cada llamada es una transferencia nueva, así que el dispositivo interpretaría el valor como otro número de registro.

#### Causas de un Error

En la HAL del STM32F4, las funciones de este ejemplo devuelven `HAL_ERROR` tanto si el dispositivo no responde como si se agota el `Timeout`; **no devuelven `HAL_TIMEOUT`**. La causa se consulta con `HAL_I2C_GetError`:

| Resultado | `HAL_I2C_GetError` | Significado |
| --- | --- | --- |
| `HAL_OK` | `HAL_I2C_ERROR_NONE` | Transferencia correcta |
| `HAL_ERROR` | `HAL_I2C_ERROR_AF` | NACK: nadie respondió, o el dispositivo rechazó un byte |
| `HAL_ERROR` | `HAL_I2C_ERROR_TIMEOUT` | La transferencia no terminó a tiempo |
| `HAL_BUSY` | No es fiable: puede conservar errores anteriores | El bus sigue ocupado tras 25 ms, o hay otra transferencia en curso |

---

## Ejemplo 3: Leer sin Bloquear (Interrupciones)

**Objetivo**: leer un sensor dejando libre el CPU mientras llegan los datos. Se usa un **MPU6050**, que entrega 14 bytes de mediciones en cada lectura.

### ¿Por Qué Usar Interrupciones?

Imagine que calienta comida en el microondas:

- **Polling**: se queda mirando el microondas hasta que termina.
- **Interrupción**: lo pone en marcha, hace otras cosas y vuelve cuando **suena el aviso**.

Leer esos 14 bytes tarda unos 1.6 ms. Parece poco, pero a 100 MHz son unos 160 000 ciclos del CPU:

```
Polling:        CPU  [ espera los 14 bytes ][ imprime ]

Interrupción:   CPU  [inicia][  otras tareas  ][ imprime ]
                I2C          [ llegan 14 bytes ]
                                               ^
                                               aviso: callback
```

Ese aviso es un **callback**: una función que usted escribe, pero que **llama la HAL** cuando termina la transferencia. Si las interrupciones son nuevas para usted, la [guía de EXTI](/PerifericosBasicos/EXTI/README.md) las explica con un botón.

### Paso 1: Habilitar las Interrupciones

A partir de la [configuración común](#preparación-del-proyecto), vaya a `Pinout & Configuration` > `Connectivity` > `I2C1` > `NVIC Settings` y habilite **las dos**:

- `I2C1 event interrupt` ✅: avisa de cada avance (dirección enviada, byte recibido...).
- `I2C1 error interrupt` ✅: avisa de los fallos, incluido el NACK.

Después, vuelva a generar el código.

>[!Important]
> Si olvida habilitarlas, `HAL_I2C_Mem_Read_IT` devuelve `HAL_OK` de todos modos, pero la lectura no funciona. Sin la de eventos nunca termina. Sin la de errores todo parece ir bien hasta que el sensor deja de responder, y entonces no llega ningún aviso.

### Paso 2: Conocer la Función y sus Callbacks

La función se llama igual, con `_IT` al final, y **no tiene `Timeout`**:

```C
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t DevAddress,
                                      uint16_t MemAddress, uint16_t MemAddSize,
                                      uint8_t *pData, uint16_t Size);
```

| Si la transferencia... | La HAL llama a... |
| --- | --- |
| Termina bien | `HAL_I2C_MemRxCpltCallback` |
| Falla | `HAL_I2C_ErrorCallback` |

>[!Important]
> Aquí `HAL_OK` significa que la lectura **se inició**. Los datos no están listos hasta que se ejecuta el callback.

### Paso 3: Preparar el MPU6050

Antes de leer sin bloquear hay que identificar el sensor y configurarlo, con las mismas funciones del [ejemplo 2](#ejemplo-2-leer-y-escribir-registros-polling). Se usan estos registros:

| Registro | Número | Para qué sirve |
| --- | --- | --- |
| `WHO_AM_I` | `0x75` | Identificación: siempre contiene `0x68` |
| `PWR_MGMT_1` | `0x6B` | Energía. Su bit 6 (`SLEEP`) vale 1 al encender: el sensor arranca dormido |
| `GYRO_CONFIG` | `0x1B` | Rango del giroscopio. Con `0x00`, ±250 dps (grados por segundo) |
| `ACCEL_CONFIG` | `0x1C` | Rango del acelerómetro. Con `0x00`, ±2 g |
| `ACCEL_XOUT_H` | `0x3B` | La primera de las 14 casillas con mediciones |

Las mediciones se leen en una sola ráfaga, a partir de `ACCEL_XOUT_H`.

**Definiciones**

```C
#define MPU6050_ADDRESS     (0x68U << 1)   /* AD0 a GND. Con AD0 a 3.3 V: (0x69U << 1) */
#define MPU6050_ID          0x68U          /* Valor esperado en WHO_AM_I */

#define GYRO_CONFIG_REG     0x1BU
#define ACCEL_XOUT_H_REG    0x3BU          /* Primer registro de la ráfaga */
#define PWR_MGMT_1_REG      0x6BU
#define PWR_MGMT_1_SLEEP    (1U << 6)      /* Bit SLEEP de PWR_MGMT_1 */
#define WHO_AM_I_REG        0x75U

#define BURST_LEN           14U            /* Acelerómetro (6) + temperatura (2) + giroscopio (6) */
#define I2C_TIMEOUT_MS      100U           /* Espera máxima por transferencia */
#define SAMPLE_PERIOD_MS    500U           /* Pausa entre lecturas */
```

**Prototipos**

```C
static HAL_StatusTypeDef MPU_ReadID(void);
static HAL_StatusTypeDef MPU_Configure(void);
static void MPU_PrintBurst(const uint8_t *d);
```

#### Identificar el Sensor

Que alguien responda en `0x68` no garantiza que sea un MPU6050: el reloj DS3231 usa la misma dirección. Por eso se lee `WHO_AM_I` antes de continuar.

Igual que en el ejemplo 2, se lee con [los dos métodos](#mem_readmem_write-frente-a-transmitreceive). En sus programas bastará con el primero.

```C
static HAL_StatusTypeDef MPU_ReadID(void)
{
  uint8_t reg = WHO_AM_I_REG;
  uint8_t id = 0;

  /* Forma 1: Mem_Read envía el número de registro y lee su contenido */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, WHO_AM_I_REG,
      I2C_MEMADD_SIZE_8BIT, &id, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("WHO_AM_I (Mem_Read):         0x%02X\r\n", id);

  /* Forma 2: los mismos dos pasos, hechos a mano */
  id = 0;
  status = HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDRESS, &reg, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  status = HAL_I2C_Master_Receive(&hi2c1, MPU6050_ADDRESS, &id, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("WHO_AM_I (Transmit/Receive): 0x%02X\r\n", id);

  if (id != MPU6050_ID)
  {
    printf(COLOR_RED "ERROR: el dispositivo no se identifica como MPU6050." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  return HAL_OK;
}
```

#### Despertar y Configurar el Sensor

Para despertar el sensor hay que poner a 0 el bit `SLEEP` de `PWR_MGMT_1` **sin alterar los demás bits**. Es la misma técnica que se usó con `OSF`: leer, modificar y escribir.

```
before              =  0100 0000      SLEEP (bit 6) vale 1: dormido
PWR_MGMT_1_SLEEP    =  0100 0000      1U << 6
~PWR_MGMT_1_SLEEP   =  1011 1111      ~ invierte todos los bits
before & ~...       =  0000 0000      & borra el bit 6 y conserva los demás
```

```C
static HAL_StatusTypeDef MPU_Configure(void)
{
  uint8_t before, value;

  /* Leer, modificar y escribir: sólo cambia el bit SLEEP */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &before, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  value = (uint8_t)(before & ~PWR_MGMT_1_SLEEP);
  status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  /* Releer para comprobar que el sensor aceptó el cambio */
  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, &value, 1, I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }
  printf("PWR_MGMT_1: 0x%02X -> 0x%02X\r\n", before, value);

  if ((value & PWR_MGMT_1_SLEEP) != 0U)
  {
    printf(COLOR_RED "ERROR: el sensor sigue en modo sleep." COLOR_RESET "\r\n");
    return HAL_ERROR;
  }

  /* Escritura con Transmit: el primer byte del buffer es el número de registro.
   * GYRO_CONFIG (0x1B) y ACCEL_CONFIG (0x1C) son consecutivos: +-250 dps y +-2 g */
  uint8_t config[] = { GYRO_CONFIG_REG, 0x00, 0x00 };
  status = HAL_I2C_Master_Transmit(&hi2c1, MPU6050_ADDRESS, config, sizeof(config),
      I2C_TIMEOUT_MS);
  if (status != HAL_OK) { return status; }

  HAL_Delay(50);   /* Arranque del giroscopio al salir de sleep (30 ms típico) */
  return HAL_OK;
}
```

En la última escritura, `GYRO_CONFIG` y `ACCEL_CONFIG` son registros consecutivos, así que se configuran los dos en una sola transferencia.

#### Convertir las Mediciones

Cada medición ocupa **2 bytes**, porque no cabe en uno. El sensor envía primero el byte alto, y hay que unirlos en un número de 16 bits con signo:

```C
/* El MPU6050 envía primero el byte alto de cada valor */
static int16_t ToInt16(const uint8_t *p)
{
  return (int16_t)((p[0] << 8) | p[1]);
}
```

El resultado todavía no tiene unidades: es un valor **crudo** (*RAW*). La hoja de datos indica cómo convertirlo según el rango elegido:

| Bytes de la ráfaga | Contenido | Conversión |
| --- | --- | --- |
| 0-5 | Aceleración X, Y, Z | `RAW / 16384` → g |
| 6-7 | Temperatura | `RAW / 340 + 36.53` → °C |
| 8-13 | Velocidad angular X, Y, Z | `RAW / 131` → dps |

Por ejemplo, si para el eje Z llegan los bytes `0x40` y `0x42`:

```
Unir los bytes:   0x40 y 0x42  ->  0x4042  =  16450
Convertir:        16450 / 16384            =  1.004 g
En el programa:   16450 * 1000 / 16384     =  1004 mg
```

El programa multiplica por 1000 **antes** de dividir. Así trabaja con enteros, sin decimales, y muestra milésimas: mg y mdps.

```C
static void MPU_PrintBurst(const uint8_t *d)
{
  /* +-2 g: 16384 LSB/g. Se multiplica por 1000 para mostrar mg sin usar float */
  printf("Accel [mg] X=%5d Y=%5d Z=%5d | ",
      ToInt16(&d[0]) * 1000 / 16384,
      ToInt16(&d[2]) * 1000 / 16384,
      ToInt16(&d[4]) * 1000 / 16384);

  /* +-250 dps: 131 LSB/dps */
  printf("Gyro [mdps] X=%7d Y=%7d Z=%7d | ",
      ToInt16(&d[8]) * 1000 / 131,
      ToInt16(&d[10]) * 1000 / 131,
      ToInt16(&d[12]) * 1000 / 131);

  /* Temp = RAW / 340 + 36.53, en centésimas de grado */
  int temp = ToInt16(&d[6]) * 100 / 340 + 3653;
  printf("Temp %s%d.%02d C\r\n", (temp < 0) ? "-" : "", abs(temp) / 100, abs(temp) % 100);
}
```

### Paso 4: Escribir el Código

Parta del código del [ejemplo 2](#código-del-ejemplo-con-polling), con estos cambios:

| Parte | Qué hacer |
| --- | --- |
| Includes y `__io_putchar` | Conservar |
| `I2C_ReportError` | Conservar, con su prototipo. Cambie `DS3231` por `MPU6050` en el mensaje |
| Definiciones, prototipos y funciones del DS3231 | Sustituir por los del MPU6050, del paso 3 |
| `MPU_StartBurst`, estado, variables globales y callbacks | Añadir |
| Bucle principal | Sustituir |

La identificación y la configuración son bloqueantes. Sólo se ejecutan al arrancar o tras un fallo, así que no vale la pena complicarlas.

**Estado de la transferencia**

El bucle principal necesita saber cómo va la lectura. Se usa una variable con cuatro valores posibles:

```C
typedef enum
{
  XFER_IDLE,    /* Sin transferencia en curso */
  XFER_BUSY,    /* La HAL está leyendo en segundo plano */
  XFER_DONE,    /* Ráfaga completa: hay datos nuevos */
  XFER_ERROR    /* La transferencia falló */
} XferState_t;
```

```C
static volatile XferState_t xfer = XFER_IDLE;   /* La modifican los callbacks */
static uint8_t burst[BURST_LEN];                /* La interrupción escribe aquí */
```

- `volatile` avisa al compilador de que `xfer` puede cambiar en cualquier momento, desde una interrupción. Sin ello, podría suponer que nunca cambia.
- `burst` es global porque la interrupción escribe en él **después** de que la función que inició la lectura haya terminado. Una variable local ya no existiría.

**Prototipo**

```C
static HAL_StatusTypeDef MPU_StartBurst(void);
```

**Iniciar la lectura**

```C
static HAL_StatusTypeDef MPU_StartBurst(void)
{
  /* Antes de iniciar: así no se borra el resultado si la interrupción llega enseguida */
  xfer = XFER_BUSY;

  return HAL_I2C_Mem_Read_IT(&hi2c1, MPU6050_ADDRESS, ACCEL_XOUT_H_REG,
      I2C_MEMADD_SIZE_8BIT, burst, BURST_LEN);
}
```

**Callbacks**

Sólo anotan el resultado. Un callback se ejecuta dentro de una interrupción, así que debe ser **muy breve**: nada de `printf` ni `HAL_Delay`. No necesitan prototipo, porque la HAL ya los declara.

```C
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1) { xfer = XFER_DONE; }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1) { xfer = XFER_ERROR; }
}
```

**Bucle principal**

En cada vuelta mira en qué estado está la lectura y hace sólo lo que corresponde. A esta técnica se le llama **máquina de estados**:

```
XFER_IDLE --(cada 500 ms)--> XFER_BUSY --(MemRxCpltCallback)--> XFER_DONE --> XFER_IDLE
                                 |
                                 +--(ErrorCallback o tiempo agotado)--> reportar y reconfigurar
```

| Estado | Qué hace el bucle |
| --- | --- |
| `XFER_IDLE` | Si ya pasaron 500 ms, inicia una lectura |
| `XFER_BUSY` | Cuenta vueltas y vigila que no tarde demasiado |
| `XFER_DONE` | Imprime los datos |
| `XFER_ERROR` | Informa del fallo y vuelve a configurar el sensor |

```C
bool     ready   = false;   /* true cuando el sensor está identificado y configurado */
uint32_t t_start = 0;       /* Instante en que se inició la última lectura */
uint32_t loops   = 0;       /* Vueltas del bucle durante la transferencia */

printf(CLEAR_SCREEN CURSOR_HOME COLOR_BOLD COLOR_CYAN
    "=== MPU6050 por registros (I2C1, interrupciones) ===" COLOR_RESET "\r\n\r\n");

while (1)
{
  HAL_StatusTypeDef status = HAL_OK;

  if (!ready)
  {
    /* Se ejecuta una vez al arrancar y después de cada fallo: puede ser bloqueante */
    status = MPU_ReadID();
    if (status == HAL_OK) { status = MPU_Configure(); }

    ready = (status == HAL_OK);
    xfer = XFER_IDLE;
    t_start = HAL_GetTick();
  }
  else
  {
    switch (xfer)
    {
      case XFER_IDLE:
        if ((HAL_GetTick() - t_start) >= SAMPLE_PERIOD_MS)
        {
          t_start = HAL_GetTick();
          loops = 0;
          status = MPU_StartBurst();   /* Regresa sin esperar los datos */
        }
        break;

      case XFER_BUSY:
        loops++;
        /* Las funciones _IT no tienen Timeout: hay que controlarlo aquí */
        if ((HAL_GetTick() - t_start) > I2C_TIMEOUT_MS) { status = HAL_BUSY; }
        break;

      case XFER_DONE:
        xfer = XFER_IDLE;
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* LED encendido */
        printf("Vueltas: %5lu | ", (unsigned long)loops);
        MPU_PrintBurst(burst);
        break;

      case XFER_ERROR:
        status = HAL_ERROR;
        break;
    }
  }

  if (status != HAL_OK)
  {
    I2C_ReportError(status);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);         /* LED apagado */
    ready = false;
    HAL_Delay(SAMPLE_PERIOD_MS);
  }

  /* Aquí puede ejecutarse cualquier otra tarea que no bloquee */
}
```

Los 500 ms se miden con `HAL_GetTick()`, que devuelve los milisegundos desde el arranque. `HAL_Delay()` detendría el bucle, así que sólo se usa al configurar y tras un fallo.

### Resultado con Interrupciones

```
=== MPU6050 por registros (I2C1, interrupciones) ===

WHO_AM_I (Mem_Read):         0x68
WHO_AM_I (Transmit/Receive): 0x68
PWR_MGMT_1: 0x40 -> 0x00
Vueltas:  2000 | Accel [mg] X=   12 Y=  -35 Z= 1004 | Gyro [mdps] X=  -1648 Y=    824 Z=   -251 | Temp 26.42 C
```

`Vueltas` indica cuántas veces se repitió el bucle principal **mientras llegaban los datos**. Con polling sería 0: es el tiempo que ahora queda libre para otras tareas. El número exacto depende del compilador y de lo que haga el bucle.

Con el sensor quieto y horizontal:

- **¿Por qué Z marca cerca de 1000 mg?** Es la gravedad: 1 g. Los otros dos ejes deben estar cerca de 0.
- **¿Por qué el giroscopio no marca 0 si está quieto?** Cada sensor tiene un pequeño error propio (*offset*) que se corrige con una calibración.
- **¿Por qué a veces aparece `PWR_MGMT_1: 0x00 -> 0x00`?** Si sólo resetea el STM32, el sensor sigue alimentado y ya estaba despierto.

>[!Note]
> `printf` sigue siendo bloqueante: cada línea tarda unos 10 ms a 115200 baudios, más que la propia lectura I2C. En una aplicación real, combine esta lectura con la [transmisión UART por interrupción](/PerifericosBasicos/UART/README.md#transmisión-por-interrupción).

### Reglas para No Equivocarse

1. **Use un buffer global o `static`**, nunca una variable local.
2. **No lea el buffer hasta `XFER_DONE`**. Antes contiene una mezcla de datos nuevos y anteriores.
3. **Declare `volatile`** las variables que compartan el callback y el bucle principal.
4. **Controle usted el tiempo de espera**. Si el bus se bloquea puede no llegar ningún callback. El ejemplo considera un fallo todo lo que pase de 100 ms.
5. **Inicie una sola transferencia a la vez en cada bus**. Si hay otra en curso, aunque sea con otro dispositivo, la HAL devuelve `HAL_BUSY`.
6. **No inicie otra transferencia desde `HAL_I2C_ErrorCallback`**. En el STM32F4, la HAL desactiva las interrupciones del I2C justo después de ese callback, y la nueva transferencia quedaría detenida.

### Para Practicar con las Interrupciones

1. Cambie `SAMPLE_PERIOD_MS` a `100` para leer diez veces por segundo.
2. Deshabilite `I2C1 event interrupt` en CubeMX, genere el código y observe el error. Es el mismo que verá si algún día olvida habilitarla.
3. Declare un contador y increméntelo donde dice `Aquí puede ejecutarse cualquier otra tarea`. Imprímalo junto a `Vueltas`: seguirá aumentando mientras se lee el sensor.
4. Incline el sensor y observe cómo la gravedad se reparte entre los ejes.
5. Cambie el rango del acelerómetro a ±4 g: escriba `0x08` en `ACCEL_CONFIG` (el último byte de `config`) y sustituya `16384` por `8192` en la conversión. En reposo, Z debe seguir cerca de 1000 mg.

### ¿Polling o Interrupciones?

| Característica | Polling (`Mem_Read`) | Interrupción (`Mem_Read_IT`) |
| --- | --- | --- |
| ¿Detiene el programa? | Sí, ~1.6 ms por ráfaga a 100 kHz | No |
| Dificultad | Baja | Media |
| Buffer de datos | Puede ser local | Global o `static` |
| Tiempo de espera | Parámetro `Timeout` | Lo controla su programa |
| Aviso de fallo | Valor devuelto | `HAL_I2C_ErrorCallback` |
| Configuración adicional | Ninguna | Interrupciones de eventos y errores |
| Recomendado para | Aprender, configurar sensores, lecturas esporádicas | Lecturas periódicas mientras se atienden otras tareas |

Empiece con polling. Pase a interrupciones cuando la espera sea un problema para el resto de su programa.

<details>
<summary><strong>Otras funciones <code>_IT</code> y sus callbacks</strong></summary>

| Función | Callback al terminar |
| --- | --- |
| `HAL_I2C_Mem_Read_IT` | `HAL_I2C_MemRxCpltCallback` |
| `HAL_I2C_Mem_Write_IT` | `HAL_I2C_MemTxCpltCallback` |
| `HAL_I2C_Master_Transmit_IT` | `HAL_I2C_MasterTxCpltCallback` |
| `HAL_I2C_Master_Receive_IT` | `HAL_I2C_MasterRxCpltCallback` |
| Cualquiera de ellas, si falla | `HAL_I2C_ErrorCallback` |

Todas esperan brevemente a que el bus quede libre antes de empezar. Con el bus sano regresan casi de inmediato, pero si SDA o SCL están retenidas en bajo pueden bloquear varios milisegundos antes de devolver `HAL_BUSY`.

</details>

---

## Solución de Problemas

Si algo no funciona, compruebe en este orden:

1. **Alimentación**: VCC a 3.3 V y GND común entre la placa, el módulo y el convertidor TTL.
2. **Cables**: SCL con `PB6` y SDA con `PB7`, sin cruzar.
3. **Pull-ups**: en el módulo o en la protoboard.
4. **Dirección**: ejecute `I2C_Scanner` y compárela con la de su código.

**La terminal**

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| No muestra nada o muestra caracteres extraños | Configuración del puerto serie | 115200 baudios, TX/RX cruzados y GND común |

**El escáner**

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| No aparece ningún dispositivo | Módulo sin alimentación, o SCL y SDA intercambiados | VCC, GND y el orden de los cables |
| `ERROR` con `SDA=0` o `SCL=0` | Falta de pull-ups, cortocircuito o un dispositivo que retiene la línea | Resistencias pull-up; desconectar los módulos uno a uno |
| `ERROR` con `SCL=1, SDA=1` | Fallo momentáneo, por ejemplo al conectar un módulo con la placa encendida | Esperar al siguiente escaneo |
| Aparecen menos dispositivos de los conectados | Direcciones repetidas | Pines de selección de dirección (`AD0`, `SDO`, `A0`...) |
| Aparece una dirección inesperada | Otro chip en el mismo módulo, o una variante con otra dirección | Hoja de datos y serigrafía del módulo |

**El DS3231**

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| `el DS3231 no responde (NACK)` | Módulo sin alimentación o mal conectado | Ejecutar `I2C_Scanner`: debe aparecer `0x68` |
| La hora es incorrecta y aparece `El reloj ya estaba en hora` | Otro programa lo ajustó antes, quizá en formato de 12 horas | Usar `FORCE_SET_TIME` como se explica en [Poner el Reloj en Hora](#poner-el-reloj-en-hora) |
| La hora vuelve a `INIT_` en cada arranque | `FORCE_SET_TIME` se quedó en `1`, o el módulo no tiene pila o está agotada | `FORCE_SET_TIME` a `0`; pila del módulo |
| `el oscilador del reloj sigue parado` | El reloj aún está arrancando tras recibir alimentación | Esperar unos segundos: el programa lo reintenta. Si continúa, revisar el módulo |
| La temperatura marca `0.00` al principio | Todavía no ha hecho la primera medición | Esperar unos segundos |

**El MPU6050**

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| `el MPU6050 no responde (NACK)` | Dirección incorrecta o módulo sin alimentación | Ejecutar `I2C_Scanner`; si aparece `0x69`, `AD0` está en alto y hay que cambiar `MPU6050_ADDRESS` |
| `WHO_AM_I` devuelve otro valor | El módulo lleva otro chip (por ejemplo, `0x70` corresponde al MPU6500) | Hoja de datos de ese chip: la conversión de temperatura puede ser distinta |
| Todas las mediciones valen 0 y la temperatura, 36.53 | El sensor sigue dormido | Escritura de `PWR_MGMT_1` |
| En `I2C_Mem_IT`, `fallo del bus I2C (estado 2, error 0x00)` tras una configuración correcta | La lectura se inició, pero no llegó ningún callback | `I2C1 event interrupt` e `I2C1 error interrupt` habilitadas en el NVIC |

En los mensajes de error, `estado` es el valor devuelto por la HAL: `1` es `HAL_ERROR` y `2` es `HAL_BUSY`.

---

## Consideraciones Importantes

- **Compruebe siempre el valor devuelto** por la HAL. Si una lectura falla, el buffer no contiene datos válidos.
- **Un ACK sólo confirma que hay alguien en esa dirección**, no qué dispositivo es. Lea su registro de identificación, si lo tiene: el MPU6050 lo tiene y el DS3231, no.
- **`WHO_AM_I` no es la dirección I2C**, aunque en el MPU6050 coincidan: devuelve `0x68` incluso con `AD0` en alto, cuando su dirección es `0x69`.
- **Empiece a 100 kHz.** Suba a 400 kHz sólo si todos los dispositivos del bus lo admiten y el cableado es corto.
- **El escáner es una herramienta de diagnóstico.** Es bloqueante, así que no lo ejecute continuamente en una aplicación final.

Cuando domine estos ejemplos, compare su código con las librerías [DS3231](</Librerias/DS3231(RTC_Module)/>) y [MPU6050](/Librerias/MPU6050/) del repositorio: usan estas mismas funciones.

---

## Estructura del Directorio

```
I2C/
├── README.md
├── I2C_Scanner/        # Ejemplo 1: escáner de direcciones del bus
├── I2C_Mem_Polling/    # Ejemplo 2: registros de un DS3231 en modo bloqueante
└── I2C_Mem_IT/         # Ejemplo 3: lectura de un MPU6050 por interrupciones
```

Cada carpeta incluye un proyecto creado con **STM32CubeIDE**, listo para su importación.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
