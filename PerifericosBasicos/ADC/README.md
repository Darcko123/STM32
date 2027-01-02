# ADC en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F103-blue)](https://www.st.com/en/microcontrollers-microprocessors/stm32f1-series.html)
[![ADC](https://img.shields.io/badge/Peripheral-ADC-orange)](https://es.wikipedia.org/wiki/Conversor_de_se%C3%B1al_anal%C3%B3gica_a_digital)

Guía para medir tensiones con el **ADC** de un **STM32** desde cero, con **STM32CubeIDE** y las funciones HAL. Muestra tres formas de leerlo (**polling**, **interrupción** y **DMA**) y termina con la lectura de varios canales.

---

## Índice

- [ADC en STM32](#adc-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es un ADC?](#qué-es-un-adc)
    - [De Número a Voltios](#de-número-a-voltios)
    - [Canales y Pines](#canales-y-pines)
    - [Conversión Única o Continua](#conversión-única-o-continua)
    - [Tiempo de Muestreo](#tiempo-de-muestreo)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del ADC1](#2-configuración-del-adc1)
    - [3. Reloj del ADC](#3-reloj-del-adc)
    - [4. Configuración del USART1](#4-configuración-del-usart1)
    - [5. Generar el Código](#5-generar-el-código)
    - [6. Conexiones Físicas](#6-conexiones-físicas)
  - [Ejemplo 1: Polling](#ejemplo-1-polling)
    - [Código con Polling](#código-con-polling)
    - [Explicación del Polling](#explicación-del-polling)
    - [Resultado con Polling](#resultado-con-polling)
  - [Ejemplo 2: Interrupción](#ejemplo-2-interrupción)
    - [Configuración para Interrupción](#configuración-para-interrupción)
    - [Código con Interrupción](#código-con-interrupción)
    - [Explicación de la Interrupción](#explicación-de-la-interrupción)
  - [Ejemplo 3: DMA](#ejemplo-3-dma)
    - [Configuración para DMA](#configuración-para-dma)
    - [Código con DMA](#código-con-dma)
    - [Explicación del DMA](#explicación-del-dma)
  - [Ejemplo 4: Varios Canales con DMA](#ejemplo-4-varios-canales-con-dma)
    - [Configuración para Varios Canales](#configuración-para-varios-canales)
    - [Código para Varios Canales](#código-para-varios-canales)
    - [Explicación de Varios Canales](#explicación-de-varios-canales)
  - [¿Qué Modo Elegir?](#qué-modo-elegir)
  - [Para Practicar](#para-practicar)
  - [Usar un STM32F4](#usar-un-stm32f4)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

La guía avanza con cuatro ejemplos. Los tres primeros miden lo mismo, un potenciómetro, de tres formas distintas:

| Orden | Proyecto | Cómo sabe el programa que la medida está lista |
| :---: | --- | --- |
| 1 | `ADC_Polling` | Espera hasta que termina |
| 2 | `ADC_Interrupt` | El ADC lo avisa con una interrupción |
| 3 | `ADC_DMA` | El DMA copia la medida a una variable y avisa |
| 4 | `ADC_DMA_Multichannel` | Igual que el 3, con tres entradas |

Empiece por el primero: es suficiente para muchos proyectos.

**Antes de empezar** conviene haber completado:

- [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto, generar el código y cargarlo en la placa.
- [UART](/PerifericosBasicos/UART/README.md): los resultados se muestran en una terminal serie.
- [EXTI](/PerifericosBasicos/EXTI/README.md), para los ejemplos 2 a 4: qué son las interrupciones y los *callbacks*.

>[!Important]
> Los cuatro proyectos son para la **Blue Pill (STM32F103C8T6)**. Si tiene una Black Pill, consulte [los cambios necesarios](#usar-un-stm32f4).

---

## Conceptos Básicos

### ¿Qué es un ADC?

Un pin normal sólo distingue dos niveles: alto o bajo. Un **ADC** (*Analog-to-Digital Converter*, convertidor analógico-digital) mide **cuánta** tensión hay en el pin y la convierte en un número.

Sirve para leer todo lo que entregue una tensión variable: potenciómetros, sensores de luz o de temperatura, baterías...

El ADC del STM32F103 es de **12 bits**: divide el rango de 0 a 3.3 V en 2¹² = 4096 escalones, numerados de **0 a 4095**.

| Tensión en el pin | Valor del ADC |
| ---: | ---: |
| 0 V | 0 |
| 0.825 V | 1024 |
| 1.65 V | 2048 |
| 3.3 V | 4095 |

>[!Warning]
> No aplique más de **3.3 V** ni tensiones negativas a un pin del ADC: puede dañar el microcontrolador.

### De Número a Voltios

Es una regla de tres:

$$V = \frac{valor \times 3.3}{4095}$$

Por ejemplo, si el ADC devuelve 2048: 2048 × 3.3 / 4095 = 1.65 V.

Los 3.3 V son la **tensión de referencia**, la que el ADC toma como máximo. En la Blue Pill es la propia alimentación, así que, si no son exactamente 3.3 V, la medida se desvía en la misma proporción.

### Canales y Pines

El ADC tiene varias entradas, llamadas **canales**, cada una unida a un pin fijo:

| Canal | Pin |
| --- | --- |
| `IN0` | `PA0` |
| `IN1` | `PA1` |
| `IN2` | `PA2` |

El ADC mide un solo canal a la vez. Para leer varios, los recorre uno tras otro. A eso se le llama **escaneo** (*scan*).

### Conversión Única o Continua

Medir una vez se llama hacer una **conversión**. En STM32CubeMX se elige qué ocurre al terminarla, con `Continuous Conversion Mode`:

- **Disabled** (única): el ADC se detiene. Para volver a medir hay que pedírselo.
- **Enabled** (continua): empieza otra de inmediato, y así sin parar.

### Tiempo de Muestreo

Antes de convertir, el ADC deja entrar la tensión del pin durante un instante, el **tiempo de muestreo** (`Sampling Time`), que se mide en ciclos del reloj del ADC. Si es demasiado corto, la medida sale mal.

Un potenciómetro de 10 kΩ necesita un tiempo largo. **55.5 ciclos** es un buen valor para empezar, y es el que se recomienda en esta guía.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F103C8T6 (Blue Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **Convertidor TTL a USB**, para ver los resultados en una terminal serie.
- **1 potenciómetro** de 1 a 10 kΩ (3 para el ejemplo 4).
- Protoboard y cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas. La placa es una Blue Pill: compruebe antes la posición de [sus puentes](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103).

Esta configuración es la del ejemplo 1 y la base de los demás. Cada ejemplo indica después qué cambia.

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) con [los cambios para la Blue Pill](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103): microcontrolador `STM32F103C8T6`, HSE de 8 MHz y reloj a 72 MHz.

### 2. Configuración del ADC1
- Acceda a `Pinout & Configuration` > `Analog` > `ADC1`.
- En `Mode`, marque `IN0`. Se configurará automáticamente el pin `PA0`.

En `Parameter Settings`, conserve los valores predeterminados:

| Parámetro | Valor |
| --- | --- |
| `Mode` | Independent mode |
| `Data Alignment` | Right alignment |
| `Scan Conversion Mode` | Disabled |
| `Continuous Conversion Mode` | Disabled |
| `Discontinuous Conversion Mode` | Disabled |
| `Number Of Conversion` | 1 |

![Polling](/PerifericosBasicos/ADC/images/ConfPolling.png)

Por último, despliegue `Rank` y cambie `Sampling Time` a **55.5 Cycles**.

>[!Note]
> Los proyectos `ADC_Polling` y `ADC_Interrupt` del repositorio conservan el valor predeterminado, 1.5 ciclos. Funcionan, pero la medida es menos exacta con un potenciómetro de 10 kΩ.

### 3. Reloj del ADC
El ADC del STM32F103 admite como máximo **14 MHz**. En la pestaña `Clock Configuration`, busque `ADC Prescaler` y seleccione **/6**. Debe quedar así:

```
72 MHz / 6 = 12 MHz
```

Si el valor aparece en rojo, supera el máximo.

### 4. Configuración del USART1
Configure el `USART1` en modo `Asynchronous` a 115200 baudios, tal como se describe en la [guía de UART](/PerifericosBasicos/UART/README.md#2-configuración-del-usart1).

El *pinout* queda así:

![PinoutPolling](/PerifericosBasicos/ADC/images/PinoutPolling.png)

### 5. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 6. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación. Un potenciómetro tiene tres patas. Al girarlo, la tensión de la pata central varía entre las de los dos extremos:

| Potenciómetro | STM32F103 |
| --- | --- |
| Un extremo | `3.3V` |
| Pata **central** | `PA0` |
| Otro extremo | `GND` |

| STM32F103 | TTL |
| --------- | --- |
| `PA9` TX  | RX  |
| `PA10` RX | TX  |
| `GND`     | GND |

---

## Ejemplo 1: Polling

>[!Note]
> Los cuatro ejemplos son **proyectos independientes**. Para pasar de uno a otro, cree un proyecto nuevo con la misma preparación, o **sustituya** el código del anterior en lugar de añadirlo debajo.

**Objetivo**: medir la tensión del potenciómetro cada 500 ms y mostrarla en la terminal.

En **polling**, el programa inicia la conversión y **espera** a que termine. Es la forma más sencilla.

### Código con Polling

Cada bloque va en la sección de `main.c` que indican sus comentarios `USER CODE`. Si un bloque incluye el `while (1)` entero, sustituya con él el que ya existe, desde `USER CODE BEGIN WHILE` hasta `USER CODE END 3`.


```C
/* USER CODE BEGIN Includes */
#include "stdio.h"   // Para sprintf()
#include "string.h"  // Para strlen()
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define ADC_TIMEOUT     1000  // Espera máxima de la conversión (ms)
#define UART_TIMEOUT    1000  // Espera máxima de la transmisión (ms)
#define SAMPLE_DELAY    500   // Pausa entre medidas (ms)
/* USER CODE END PD */

/* USER CODE BEGIN PV */
uint32_t ADC_VAL;    // Valor medido (0-4095)
char buffer[15];     // Texto que se envía por UART
/* USER CODE END PV */
```

```C
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_ADC_Start(&hadc1);                                         // 1. Iniciar
    if (HAL_ADC_PollForConversion(&hadc1, ADC_TIMEOUT) == HAL_OK)  // 2. Esperar
    {
      ADC_VAL = HAL_ADC_GetValue(&hadc1);                          // 3. Leer
    }
    HAL_ADC_Stop(&hadc1);                                          // 4. Detener

    sprintf(buffer, "ADC: %lu\r\n", ADC_VAL);                      // 5. Mostrar
    HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), UART_TIMEOUT);

    HAL_Delay(SAMPLE_DELAY);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

### Explicación del Polling

`hadc1` es la variable que representa al ADC1. La crea STM32CubeMX y se pasa con `&` a todas las funciones.

1. **`HAL_ADC_Start`** inicia una conversión.
2. **`HAL_ADC_PollForConversion`** espera a que termine. Devuelve `HAL_OK` si todo fue bien. Si pasan 1000 ms sin que acabe, abandona la espera. En la práctica tarda unos microsegundos.
3. **`HAL_ADC_GetValue`** devuelve el resultado, de 0 a 4095.
4. **`HAL_ADC_Stop`** apaga el ADC hasta la próxima medida, lo que ahorra energía.
5. **`sprintf`** convierte el número en texto y **`HAL_UART_Transmit`** lo envía. `%lu` es el formato para una variable `uint32_t`.

### Resultado con Polling

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa) y abra una terminal serie a **115200 baudios, 8N1**. Al girar el potenciómetro, el valor cambia entre 0 y 4095:

![ResultadoPolling](/PerifericosBasicos/ADC/images/ResultPolling.png)

Es normal que las últimas cifras varíen aunque no lo toque: siempre hay algo de ruido eléctrico.

---

## Ejemplo 2: Interrupción

**Objetivo**: recibir un **aviso** cuando la medida esté lista, en lugar de esperarla.

### Configuración para Interrupción

A partir de la [configuración común](#preparación-del-proyecto), en `Analog` > `ADC1`:

1. En `Parameter Settings`, cambie `Continuous Conversion Mode` a **Enabled**.

   ![Interrupt](/PerifericosBasicos/ADC/images/ConfInterrupt.png)

2. En `NVIC Settings`, habilite `ADC1 and ADC2 global interrupts` ✅.

   ![NVIC](/PerifericosBasicos/ADC/images/NVICInterrupt.png)

3. Vuelva a generar el código.

### Código con Interrupción

Los `#include` y las variables son los del ejemplo 1. Cambia lo siguiente:

```C
  /* USER CODE BEGIN 2 */
  HAL_ADC_Start_IT(&hadc1);   // Se inicia una sola vez
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

```C
/* USER CODE BEGIN 4 */
/**
  * @brief  Lo llama la HAL cada vez que el ADC termina una conversión.
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  ADC_VAL = HAL_ADC_GetValue(&hadc1);

  sprintf(buffer, "ADC: %lu\r\n", ADC_VAL);
  HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), 100);
}
/* USER CODE END 4 */
```

### Explicación de la Interrupción

- **`HAL_ADC_Start_IT`** inicia el ADC y regresa de inmediato. Como el modo es continuo, basta con llamarla una vez.
- **`HAL_ADC_ConvCpltCallback`** es un *callback*: usted lo escribe, pero lo llama la HAL cuando hay una medida nueva. El nombre debe ser exactamente ese.
- El `while (1)` está vacío: todo ocurre en el *callback*.

>[!Warning]
> Este ejemplo transmite por UART **dentro** de la interrupción para que el código sea corto. No lo haga en un programa real. El ADC termina una conversión cada pocos microsegundos y enviar el texto tarda casi 1 ms, así que la CPU pasa casi todo el tiempo en la interrupción y al `while (1)` no le queda tiempo para otras tareas. Lo correcto es que el *callback* sólo active una bandera, como en el [ejemplo 3](#ejemplo-3-dma).

---

## Ejemplo 3: DMA

**Objetivo**: que las medidas lleguen solas a una variable y mostrar también los voltios.

El **DMA** (*Direct Memory Access*) es un circuito que copia datos entre un periférico y la memoria **sin usar la CPU**. Aquí copia cada resultado del ADC a la variable `ADC_VAL` y avisa al terminar.

### Configuración para DMA

A partir de la [configuración común](#preparación-del-proyecto), en `Analog` > `ADC1`:

1. En `Parameter Settings`, cambie `Continuous Conversion Mode` a **Enabled**.

   ![DMA](/PerifericosBasicos/ADC/images/ConfDMA.png)

2. En `DMA Settings`, pulse `Add`, elija `ADC1` y ajuste:

   | Parámetro | Valor | Por qué |
   | --- | --- | --- |
   | `Mode` | **Circular** | Al terminar vuelve a empezar solo. Con `Normal` se detendría tras la primera medida |
   | `Increment Address` | Sólo `Memory` | Siempre se lee del ADC, pero se escribe en posiciones consecutivas |
   | `Data Width` | Half Word | 16 bits, donde cabe un resultado de 12 |

   ![DMA_Settings](/PerifericosBasicos/ADC/images/DMASettigns.png)

3. Para mostrar decimales con `%.2f`, vaya a `Project` > `Properties` > `C/C++ Build` > `Settings` > `MCU/MPU Settings` y marque `Use float with printf from newlib-nano`. Sin esa casilla, la biblioteca de C reducida que usa el proyecto no imprime decimales.
4. Vuelva a generar el código.

La interrupción del DMA se habilita sola; no hay que tocar el NVIC.

### Código con DMA

Los `#include` son los del [ejemplo 1](#código-con-polling).

```C
/* USER CODE BEGIN PD */
#define BUFFER_SIZE        20    // Tamaño del texto que se envía
#define ADC_BUFFER_SIZE    1     // Cantidad de medidas que copia el DMA
#define VREF               3.3f  // Tensión de referencia (V)
#define ADC_RESOLUTION     4095  // Valor máximo del ADC (2^12 - 1)
#define DISPLAY_DELAY      100   // Pausa entre mensajes (ms)
/* USER CODE END PD */

/* USER CODE BEGIN PV */
uint16_t ADC_VAL[ADC_BUFFER_SIZE];   // El DMA escribe aquí
char buffer[BUFFER_SIZE];
volatile uint8_t adc_ready = 0;      // Vale 1 cuando hay una medida nueva
/* USER CODE END PV */
```

```C
  /* USER CODE BEGIN 2 */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC_VAL, ADC_BUFFER_SIZE);
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    if (adc_ready == 1)
    {
      adc_ready = 0;   // Bajar la bandera para no repetir la misma medida

      float voltage = (ADC_VAL[0] * VREF) / ADC_RESOLUTION;

      sprintf(buffer, "ADC: %u (%.2fV)\r\n", ADC_VAL[0], voltage);
      HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), 100);
    }

    HAL_Delay(DISPLAY_DELAY);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

```C
/* USER CODE BEGIN 4 */
/**
  * @brief  Lo llama la HAL cuando el DMA termina de copiar las medidas.
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    adc_ready = 1;
  }
}
/* USER CODE END 4 */
```

### Explicación del DMA

- **`HAL_ADC_Start_DMA`** recibe el ADC, **dónde** guardar los resultados y **cuántos** copiar antes de avisar.
- **`(uint32_t *)`** es una conversión de tipo (*cast*). La función exige un puntero a 32 bits, aunque los datos sean de 16. El DMA respeta el `Data Width` configurado, así que no hay problema.
- **`adc_ready` es una bandera**: el *callback* la pone a 1 y el bucle principal hace el trabajo. Así la interrupción es muy breve.
- **`volatile`** avisa al compilador de que `adc_ready` cambia desde una interrupción. Sin ello, el bucle podría no ver nunca el cambio.
- **`hadc->Instance == ADC1`** comprueba qué ADC avisa. Es útil en microcontroladores con varios.

La terminal muestra, por ejemplo:

```
ADC: 2048 (1.65V)
```

>[!Note]
> Con `ADC_BUFFER_SIZE` igual a 1, el DMA todavía interrumpe después de cada medida. Su ventaja aparece al copiar muchas de una vez: con 100, habría un solo aviso de fin por cada 100 medidas.

---

## Ejemplo 4: Varios Canales con DMA

**Objetivo**: leer tres potenciómetros, en `PA0`, `PA1` y `PA2`.

Al medir varios canales, todos los resultados pasan por el mismo registro del ADC: si no se recogen a tiempo, uno borra al anterior. El DMA los guarda en orden en un arreglo, por lo que es la forma recomendada.

```
PA0 (IN0) ──> Rank 1 ──> ADC_VAL[0]
PA1 (IN1) ──> Rank 2 ──> ADC_VAL[1]
PA2 (IN2) ──> Rank 3 ──> ADC_VAL[2]
```

El **Rank** es el turno de cada canal.

### Configuración para Varios Canales

A partir de la [configuración común](#preparación-del-proyecto), en `Analog` > `ADC1`:

1. Marque `IN0`, `IN1` e `IN2`.
2. En `Parameter Settings`:

   | Parámetro | Valor |
   | --- | --- |
   | `Number Of Conversion` | **3** |
   | `Scan Conversion Mode` | Enabled (se activa solo al pedir 3 conversiones) |
   | `Continuous Conversion Mode` | **Disabled** |

3. Despliegue cada `Rank` y asígnele su canal:

   | Rank | `Channel` | `Sampling Time` |
   | :---: | --- | --- |
   | 1 | **Channel 0** | 55.5 Cycles |
   | 2 | **Channel 1** | 55.5 Cycles |
   | 3 | **Channel 2** | 55.5 Cycles |

4. En `DMA Settings`, añada `ADC1` en modo **Circular**, igual que en el [ejemplo 3](#configuración-para-dma).
5. Vuelva a generar el código.

En la imagen, `Continuous Conversion Mode` está en `Enabled`. **Déjelo en `Disabled`**, como en la tabla: el programa inicia cada secuencia.

![Configuración de tres canales](/PerifericosBasicos/ADC/images/ConfDMAMultichannel.png)

>[!Note]
> Si importa el proyecto del repositorio, verá algunas diferencias:
>
> - El proyecto configura también `PB2` como salida y define un `HAL_ADC_ConvHalfCpltCallback` vacío. No se usan.
> - El proyecto usa tiempos de muestreo distintos en cada canal (41.5, 55.5 y 71.5 ciclos). No es necesario: sólo muestra que se pueden elegir por separado.
> - El proyecto no configura el reloj, así que funciona a **8 MHz** con el oscilador interno. No afecta al resultado.

Conecte los tres potenciómetros como en las [conexiones físicas](#6-conexiones-físicas), cada uno con su pata central en `PA0`, `PA1` o `PA2`.

### Código para Varios Canales

Los `#include` son los del [ejemplo 1](#código-con-polling).

```C
/* USER CODE BEGIN PD */
#define BUFFER_SIZE        55    // Tamaño del texto que se envía
#define ADC_BUFFER_SIZE    3     // Una medida por canal
#define DISPLAY_DELAY      100   // Pausa entre mensajes (ms)
/* USER CODE END PD */

/* USER CODE BEGIN PV */
uint16_t ADC_VAL[ADC_BUFFER_SIZE];
char buffer[BUFFER_SIZE];
volatile uint8_t adc_ready = 0;
/* USER CODE END PV */
```

```C
  /* USER CODE BEGIN 2 */
  HAL_ADCEx_Calibration_Start(&hadc1);   // Antes de la primera conversión
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)ADC_VAL, ADC_BUFFER_SIZE);
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_ADC_Start(&hadc1);   // Pedir otra secuencia de 3 conversiones

    if (adc_ready == 1)
    {
      adc_ready = 0;

      sprintf(buffer, "ADC1: %u\tADC2: %u\tADC3: %u\n\n\r",
              ADC_VAL[0], ADC_VAL[1], ADC_VAL[2]);
      HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), HAL_MAX_DELAY);

      HAL_Delay(DISPLAY_DELAY);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

El *callback* `HAL_ADC_ConvCpltCallback` es el mismo del [ejemplo 3](#código-con-dma).

### Explicación de Varios Canales

- **`HAL_ADCEx_Calibration_Start`** corrige un pequeño error propio de cada chip. Se llama una vez, antes de empezar a medir. También puede añadirla a los demás ejemplos.
- **`ADC_BUFFER_SIZE` vale 3**, igual que `Number Of Conversion`. Si no coinciden, los valores acaban en posiciones equivocadas.
- **`HAL_ADC_Start`** inicia cada secuencia, porque el modo continuo está deshabilitado. El DMA sigue activo: en modo circular no hay que reiniciarlo.
- En los textos `ADC1`, `ADC2` y `ADC3`, el número indica el potenciómetro. Los tres se leen con el mismo periférico, el ADC1.

La terminal muestra, por ejemplo, esta línea, seguida de otra en blanco:

```
ADC1: 2048	ADC2: 1024	ADC3: 4095
```

>[!Tip]
> El proyecto del repositorio declara también `adc_history` y `adc_index`, que todavía no usa. Sirven como punto de partida para un filtro que promedie las últimas medidas y reduzca el ruido.

---

## ¿Qué Modo Elegir?

| Característica | Polling | Interrupción | DMA |
| --- | --- | --- | --- |
| ¿Detiene el programa? | Sí, mientras mide | No | No |
| Trabajo de la CPU | Espera cada medida | Atiende cada medida | Atiende cada bloque de medidas |
| Dificultad | Baja | Media | Alta |
| Varios canales | Poco práctico | Poco práctico | **Recomendado** |
| Recomendado para | Aprender, medidas ocasionales | Medidas espaciadas mientras se atienden otras tareas | Muchas medidas seguidas o varios canales |

---

## Para Practicar

1. En el ejemplo 1, muestre también los voltios. Sin decimales de `printf`, calcule milivoltios: `ADC_VAL * 3300 / 4095`.
2. Encienda el LED de `PC13` cuando la tensión supere 2 V.
3. Conecte `PA0` directamente a `GND` y después a `3.3V`. ¿Obtiene 0 y 4095?
4. En el ejemplo 1, sume 16 medidas y divida entre 16. Compare cuánto varían las últimas cifras.

---

## Usar un STM32F4

En la Black Pill (STM32F411) y otros STM32F4, los ejemplos funcionan igual con estos cambios de configuración:

| Aspecto | STM32F103 | STM32F4 |
| --- | --- | --- |
| Reloj del ADC | `ADC Prescaler` en `Clock Configuration`, máximo 14 MHz | `Clock Prescaler` en `Parameter Settings`: `PCLK2 divided by 4` |
| `Resolution` | Fija, 12 bits | Elegir `12 bits` |
| `Sampling Time` | 55.5 Cycles | 56 Cycles |
| Interrupción en el NVIC | `ADC1 and ADC2 global interrupts` | `ADC1 global interrupt` |
| DMA | DMA1 Channel 1 | DMA2 Stream 0 |
| **`DMA Continuous Requests`** | No existe | **Enabled**, después de añadir el DMA. Sin ella, el DMA se detiene tras la primera vuelta |
| `HAL_ADCEx_Calibration_Start` | Disponible | No existe: elimine la línea |

>[!Warning]
> En la Black Pill, `PA0` es también el botón **KEY**, que lo une a GND. Con el potenciómetro conectado, no lo pulse, o use otro canal, como `IN1` (`PA1`).

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| La terminal no muestra nada, o muestra caracteres extraños | Configuración del puerto serie | 115200 baudios, TX/RX cruzados y GND común |
| El valor cambia al azar y no responde al potenciómetro | `PA0` está al aire | Pata **central** del potenciómetro en `PA0` |
| Siempre 0 o siempre 4095 | Una pata sin conectar | Los extremos del potenciómetro a 3.3 V y GND |
| El valor nunca llega a los extremos, o salta mucho | Tiempo de muestreo corto | `Sampling Time` a 55.5 ciclos |
| Muestra una sola medida y se detiene | DMA en modo `Normal`, o falta `DMA Continuous Requests` en un STM32F4 | `Mode` en `Circular`; [Usar un STM32F4](#usar-un-stm32f4) |
| Muestra `ADC: 2048 (V)`, sin el número | `printf` sin soporte de decimales | Paso 3 de la [configuración para DMA](#configuración-para-dma) |
| Los tres canales muestran el mismo valor | Todos los `Rank` tienen el mismo canal | `Channel 0`, `1` y `2` en los ranks 1, 2 y 3 |

---

## Consideraciones Importantes

- **Nunca supere los 3.3 V** en una entrada del ADC. Para medir una tensión mayor, redúzcala con un divisor de dos resistencias.
- **No use cables largos** ni los pase junto a motores: añaden ruido.
- **Promediar varias medidas** es la forma más sencilla de reducir el ruido.
- **No procese datos dentro del *callback*.** Active una bandera y haga el trabajo en el bucle principal.

---

## Estructura del Directorio

```
ADC/
├── README.md
├── images/
├── ADC_Polling/             # Ejemplo 1: un canal, esperando cada conversión
├── ADC_Interrupt/           # Ejemplo 2: un canal, con interrupción
├── ADC_DMA/                 # Ejemplo 3: un canal con DMA, en voltios
└── ADC_DMA_Multichannel/    # Ejemplo 4: tres canales con DMA
```

Cada carpeta incluye un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

**Siguiente paso**: [ServomotorPotentiometer](/PerifericosBasicos/ServomotorPotentiometer/README.md) usa el ADC para mover un servomotor.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
