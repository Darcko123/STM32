# Blink (Hola Mundo) en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![GPIO](https://img.shields.io/badge/Peripheral-GPIO-orange)](https://es.wikipedia.org/wiki/GPIO)

Guía para crear su **primer programa** en un **STM32**: hacer parpadear el LED de la placa. Es el punto de partida de todas las demás guías, así que no requiere experiencia previa con microcontroladores.

---

## Índice

- [Blink (Hola Mundo) en STM32](#blink-hola-mundo-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es un GPIO?](#qué-es-un-gpio)
    - [¿Qué es la HAL?](#qué-es-la-hal)
    - [El LED Integrado](#el-led-integrado)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Dar Nombre al Proyecto](#2-dar-nombre-al-proyecto)
    - [3. Habilitar el Cristal Externo (HSE)](#3-habilitar-el-cristal-externo-hse)
    - [4. Habilitar la Depuración por Serial Wire](#4-habilitar-la-depuración-por-serial-wire)
    - [5. Configurar la Velocidad del Reloj](#5-configurar-la-velocidad-del-reloj)
    - [6. Configurar el Pin del LED](#6-configurar-el-pin-del-led)
    - [7. Generar el Código](#7-generar-el-código)
    - [8. Conexiones Físicas](#8-conexiones-físicas)
  - [Dónde Colocar el Código](#dónde-colocar-el-código)
  - [Ejemplo: Parpadeo del LED](#ejemplo-parpadeo-del-led)
    - [Forma 1: `HAL_GPIO_WritePin` con 0 y 1](#forma-1-hal_gpio_writepin-con-0-y-1)
    - [Forma 2: `HAL_GPIO_WritePin` con Constantes](#forma-2-hal_gpio_writepin-con-constantes)
    - [Forma 3: `HAL_GPIO_TogglePin`](#forma-3-hal_gpio_togglepin)
  - [Cargar el Programa en la Placa](#cargar-el-programa-en-la-placa)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Si Usa una Blue Pill (STM32F103)](#si-usa-una-blue-pill-stm32f103)
  - [Solución de Problemas](#solución-de-problemas)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

Un *blink* enciende y apaga un LED sin parar. Es el «Hola Mundo» de los microcontroladores: si el LED parpadea, sabe que la placa, el programador y el entorno de desarrollo funcionan.

En esta guía aprenderá a:

1. Crear y configurar un proyecto en **STM32CubeIDE**.
2. Escribir el código en el lugar correcto.
3. Cargarlo en la placa.

El proyecto terminado está en la carpeta `HolaMundo`. Puede [importarlo](/PerifericosBasicos/README.md#importar-un-proyecto) o crear el suyo siguiendo los pasos. Si encuentra un término desconocido, consulte el [glosario](/PerifericosBasicos/README.md#glosario).

---

## Conceptos Básicos

### ¿Qué es un GPIO?

Un **GPIO** (*General Purpose Input/Output*) es un pin que se controla desde el programa. Puede trabajar de dos formas:

- **Salida**: el programa decide la tensión del pin. En **nivel alto** hay 3.3 V y en **nivel bajo**, 0 V. Sirve para encender un LED.
- **Entrada**: el programa lee la tensión que llega al pin. Sirve para leer un [botón](/PerifericosBasicos/ButtonToggleLed/README.md).

Los pines se agrupan en **puertos**, identificados con una letra. `PC13` es el pin **13** del puerto **C**. En el código, el puerto y el pin se escriben por separado: `GPIOC` y `GPIO_PIN_13`.

### ¿Qué es la HAL?

La **HAL** (*Hardware Abstraction Layer*) es una biblioteca de STMicroelectronics con funciones ya escritas para manejar el microcontrolador. Con ella basta con llamar a `HAL_GPIO_WritePin()` para cambiar un pin, sin conocer los detalles internos del chip. Todas sus funciones empiezan por `HAL_`.

### El LED Integrado

La Black Pill tiene un LED conectado a `PC13`. Está conectado entre 3.3 V y el pin, no entre el pin y GND:

```
3.3 V ──[ resistencia ]──▶|── PC13
                         LED
```

Por eso funciona **al revés** de lo que cabría esperar:

| Nivel de `PC13` | ¿Pasa corriente? | LED |
| --- | --- | --- |
| Bajo (0 V) | Sí, de 3.3 V hacia el pin | **Encendido** |
| Alto (3.3 V) | No: hay 3.3 V en ambos lados | Apagado |

A esto se le llama **activo en bajo**.

---

## Componentes Requeridos

- **STM32CubeIDE**, versión **1.19** o una anterior: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html). Elija la versión en la lista de la página de descarga.
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible. Con una Blue Pill, consulte [los cambios necesarios](#si-usa-una-blue-pill-stm32f103).
- **Programador/depurador**: ST-Link V2. Graba el programa en la placa y permite detenerlo para buscar errores (*depurar*).
- **4 cables** para unir el ST-Link con la placa.

>[!Important]
> **Desde la versión 2.0, STM32CubeIDE ya no incluye STM32CubeMX**, la herramienta gráfica de configuración que usan todas las guías. Con la 1.19 todo está en un solo programa, como en las imágenes.
>
> Si prefiere la 2.x, instale también [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) por separado: cree y configure ahí el proyecto, elija `STM32CubeIDE` como `Toolchain / IDE` en `Project Manager`, genere el código e impórtelo en STM32CubeIDE. Los valores de las guías son los mismos.

---

## Preparación del Proyecto

### 1. Crear un Nuevo Proyecto

- Abra STM32CubeIDE y vaya a `File` > `New` > `STM32 Project`.

![Crear archivo](/PerifericosBasicos/HelloWorld/images/CrearArchivo.png)

- En `Commercial Part Number`, busque el microcontrolador: **STM32F411CEU6**.
- Selecciónelo en la lista y haga clic en `Next`.

![Selector de microcontrolador](/PerifericosBasicos/HelloWorld/images/MPUSelector.png)

### 2. Dar Nombre al Proyecto

- Asigne un nombre (por ejemplo, `HolaMundo`). Evite los espacios y los acentos.
- Seleccione `C` como lenguaje, `Executable` como tipo de binario y `STM32Cube` como tipo de proyecto.
- Haga clic en `Finish`.

![Datos del proyecto](/PerifericosBasicos/HelloWorld/images/STM32Project.png)

>[!Note]
> La primera vez que use este microcontrolador, el programa le pedirá aceptar una licencia y descargará los archivos necesarios. Puede tardar unos minutos.
>
> ![Acuerdo de licencia](/PerifericosBasicos/HelloWorld/images/LicensingAgreement.png)

Al terminar se abre el archivo `.ioc`, que contiene la configuración del microcontrolador. Se edita con una herramienta gráfica integrada, **STM32CubeMX**:

![Vista del archivo .ioc](/PerifericosBasicos/HelloWorld/images/Pinout.png)

### 3. Habilitar el Cristal Externo (HSE)

El **reloj** marca el ritmo al que trabaja el microcontrolador. La placa incluye un cristal que genera un reloj muy preciso, el **HSE** (*High Speed External*), pero hay que habilitarlo:

- En `Pinout & Configuration`, abra `System Core` > `RCC`.
- En `High Speed Clock (HSE)`, cambie `Disable` por `Crystal/Ceramic Resonator`.

### 4. Habilitar la Depuración por Serial Wire

- Abra `System Core` > `SYS`.
- En `Debug`, cambie `Disable` por `Serial Wire`.

Esto reserva los pines `PA13` y `PA14` para el ST-Link.

>[!Important]
> No omita este paso. Sin él, el programa puede cargarse una vez, pero después el ST-Link quizá no logre conectarse. Si le ocurre, consulte la [solución de problemas](#solución-de-problemas).

### 5. Configurar la Velocidad del Reloj

Abra la pestaña `Clock Configuration`. Muestra el camino del reloj, de izquierda a derecha:

1. Compruebe que la frecuencia de entrada del `HSE` sea **25** MHz, la del cristal de la Black Pill.
2. En `PLL Source Mux`, seleccione **HSE**.

   ![HSE](/PerifericosBasicos/HelloWorld/images/HSE.png)

3. En `System Clock Mux`, seleccione **PLLCLK**. El **PLL** es un circuito que multiplica la frecuencia del cristal.
4. En `HCLK (MHz)`, escriba **100** y pulse `Enter`. Es la velocidad máxima del STM32F411. STM32CubeMX calcula el resto de los valores.

   ![HCLK](/PerifericosBasicos/HelloWorld/images/HCLK.png)

Ningún valor debe quedar en rojo.

### 6. Configurar el Pin del LED

- Vuelva a `Pinout & Configuration`.
- Haga clic sobre el pin `PC13` en el dibujo del microcontrolador.
- Seleccione `GPIO_Output`.

![GPIO_Output](/PerifericosBasicos/HelloWorld/images/GPIO_Output.png)

### 7. Generar el Código

Haga clic en el icono del engranaje amarillo (`Device Configuration Tool Code Generation`). También se genera al guardar el archivo `.ioc`, si acepta la pregunta que aparece.

![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

STM32CubeIDE escribe por usted todo el código de configuración. El archivo en el que trabajará es `Core/Src/main.c`.

### 8. Conexiones Físicas

El LED ya está en la placa. Sólo hay que conectar el ST-Link, con la placa **desconectada** de la alimentación:

| ST-Link V2 | Black Pill |
| --- | --- |
| `SWDIO` | `DIO` (`PA13`) |
| `SWCLK` | `SCK` o `CLK` (`PA14`) |
| `GND` | `GND` |
| `3.3V` | `3V3` |

Estos cuatro pines están en un extremo de la placa. El orden cambia de un ST-Link a otro, así que guíese por los nombres impresos y no por la posición.

>[!Warning]
> El cable de `3.3V` alimenta la placa. Si la alimenta por el conector USB, **no** conecte ese cable.

---

## Dónde Colocar el Código

STM32CubeIDE genera `main.c` con secciones delimitadas por los comentarios `USER CODE BEGIN` y `USER CODE END`. Escriba siempre **entre** esos dos comentarios:

```C
/* USER CODE BEGIN 2 */
   /* Su código va aquí */
/* USER CODE END 2 */
```

Esos comentarios **ya existen** en el archivo. Las guías los repiten en sus ejemplos sólo para indicar el lugar: busque la sección con el mismo nombre y pegue el contenido dentro, sin duplicar los comentarios. Lo mismo ocurre con `int main(void)`: ya está en el archivo.

Hay una excepción: si el ejemplo incluye el bucle `while (1)` entero, **sustituya** con él el que ya existe, desde `/* USER CODE BEGIN WHILE */` hasta `/* USER CODE END 3 */`, ambas líneas incluidas.

>[!Warning]
> Todo lo que escriba fuera de esas secciones **se borra** al volver a generar el código desde el archivo `.ioc`.

Las secciones más usadas son:

| Qué quiere escribir | Sección |
| --- | --- |
| `#include` | `USER CODE BEGIN Includes` |
| Constantes (`#define`) | `USER CODE BEGIN PD` |
| Variables globales | `USER CODE BEGIN PV` |
| Prototipos de funciones | `USER CODE BEGIN PFP` |
| Código que se ejecuta **una vez**, al arrancar | `USER CODE BEGIN 2` |
| Código que se **repite** sin parar | `USER CODE BEGIN WHILE` o `USER CODE BEGIN 3` |
| Funciones propias | `USER CODE BEGIN 4` |

Un programa de microcontrolador nunca termina: prepara el hardware una vez y después repite el contenido del `while (1)`, el **bucle principal**.

---

## Ejemplo: Parpadeo del LED

Hay tres formas de escribir el mismo parpadeo. **Elija una**: en `main.c`, borre desde la línea `/* USER CODE BEGIN WHILE */` hasta `/* USER CODE END 3 */`, ambas incluidas, y pegue en su lugar el código que se muestra.

>[!Note]
> El proyecto `HolaMundo` incluye las tres, una detrás de otra y con tiempos distintos (2 s, 1 s y 0.3 s), para que pueda compararlas.

### Forma 1: `HAL_GPIO_WritePin` con 0 y 1

`HAL_GPIO_WritePin` fija el nivel de un pin:

| Parámetro | Qué es | En el ejemplo |
| --- | --- | --- |
| `GPIOx` | Puerto | `GPIOC` |
| `GPIO_Pin` | Pin | `GPIO_PIN_13` |
| `PinState` | Nivel: `0` (bajo) o `1` (alto) | `0` o `1` |

`HAL_Delay` detiene el programa los **milisegundos** indicados. Sin esas pausas, el LED cambiaría tan rápido que parecería siempre encendido.

```C
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 0);   /* Encender: el LED es activo en bajo */
    HAL_Delay(1000);                            /* Esperar 1 segundo */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 1);   /* Apagar */
    HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

>[!Tip]
> Mientras escribe, pulse `Ctrl` + `Espacio` para que el IDE complete los nombres.

### Forma 2: `HAL_GPIO_WritePin` con Constantes

Hace exactamente lo mismo, pero se lee mejor. `GPIO_PIN_RESET` equivale a 0 y `GPIO_PIN_SET`, a 1:

```C
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   /* Encender */
    HAL_Delay(1000);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);     /* Apagar */
    HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

### Forma 3: `HAL_GPIO_TogglePin`

`HAL_GPIO_TogglePin` **invierte** el nivel del pin: si estaba en alto lo pone en bajo, y viceversa. No necesita el tercer parámetro. Es la forma más corta para un parpadeo:

```C
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);   /* Cambiar de estado */
    HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

---

## Cargar el Programa en la Placa

1. Conecte el ST-Link a la placa, como se indica en [Conexiones Físicas](#8-conexiones-físicas), y después al puerto USB de la computadora.
2. Haga clic en el icono verde de reproducción (`Run`).

   ![Botón Run](/PerifericosBasicos/HelloWorld/images/FlecaVerde.png)

3. Si aparece una ventana para guardar los archivos, pulse `OK`.

   ![Guardar y lanzar](/PerifericosBasicos/HelloWorld/images/SaveLaunch.png)

4. La primera vez aparece la configuración de depuración. Conserve los valores predeterminados y pulse `OK`.

   ![Configuración de depuración](/PerifericosBasicos/HelloWorld/images/EditConfig.png)

STM32CubeIDE compila el proyecto y lo graba en la placa. En la consola debe aparecer `Download verified successfully`.

---

## Resultado

El LED de la placa se enciende un segundo y se apaga otro, de forma continua. El proyecto `HolaMundo` del repositorio alterna, en cambio, las tres formas con tiempos distintos. El programa queda grabado: seguirá funcionando aunque desconecte la placa y la vuelva a alimentar.

---

## Para Practicar

1. Cambie los tiempos de `HAL_Delay` y observe el parpadeo.
2. Haga que el LED dé dos destellos cortos y una pausa larga.
3. Configure `PB12` como `GPIO_Output`, conecte un LED externo (`PB12` → resistencia de 330 Ω → LED → GND) y haga que parpadee a la vez. Observe que ese LED **sí** se enciende con `GPIO_PIN_SET`.

---

## Si Usa una Blue Pill (STM32F103)

Algunas guías usan la **Blue Pill**. Los pasos son los mismos, con estos cambios:

| Paso | Black Pill (STM32F411) | Blue Pill (STM32F103) |
| --- | --- | --- |
| 1. Microcontrolador | `STM32F411CEU6` | `STM32F103C8T6` |
| 5. Frecuencia de entrada del `HSE` | 25 MHz | **8 MHz** |
| 5. `HCLK` máximo | 100 MHz | **72 MHz** |
| 6. LED integrado | `PC13`, activo en bajo | `PC13`, activo en bajo |

Al escribir `72` en `HCLK`, STM32CubeMX ajusta el PLL y deja el bus APB1 a 36 MHz, su máximo. Los dos puentes amarillos de la placa (`BOOT0` y `BOOT1`) deben estar en la posición **0**.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| `No ST-LINK detected` | La computadora no reconoce el ST-Link | Cable o puerto USB. En Windows, instale el controlador (*driver*) [STSW-LINK009](https://www.st.com/en/development-tools/stsw-link009.html) |
| `Target not found` o `Error in initializing ST-LINK device` | El ST-Link no encuentra la placa | Los 4 cables, sobre todo `SWDIO` y `SWCLK`, y la alimentación |
| Se pudo cargar una vez y después ya no | Faltó habilitar `Serial Wire` | Mantenga pulsado `NRST` (reset), pulse `Run` y suéltelo en cuanto aparezca en la consola `STMicroelectronics ST-LINK GDB server`. Puede necesitar varios intentos. Después corrija el [paso 4](#4-habilitar-la-depuración-por-serial-wire) |
| El programa se carga, pero el LED no parpadea | El código está fuera del `while (1)`, o el pin no es `GPIO_Output` | Posición del código y [paso 6](#6-configurar-el-pin-del-led). Pulse `NRST` para reiniciar |
| El LED no parpadea nunca, aunque el código es correcto | El cristal no arranca o su frecuencia es incorrecta, y el programa se detiene en `Error_Handler` | Frecuencia del `HSE` en el [paso 5](#5-configurar-la-velocidad-del-reloj) |
| La consola muestra `error:` y no se carga nada | Hay un error al escribir o pegar el código | La primera línea con `error:`: indica el archivo y la línea. Lo habitual es un `;` o una llave `}` que falta o sobra |
| Su código desapareció | Estaba fuera de las secciones `USER CODE` | [Dónde colocar el código](#dónde-colocar-el-código) |
| No aparece `STM32 Project`, o el `.ioc` no se abre como en las imágenes | Usa STM32CubeIDE 2.x | [Componentes requeridos](#componentes-requeridos) |
| STM32CubeIDE rechaza el chip por no ser original | Algunas placas económicas llevan un microcontrolador clónico | Instale [STM32CubeProgrammer](https://www.st.com/en/development-tools/stm32cubeprog.html) y grabe con él el archivo `.elf` de la carpeta `Debug` del proyecto |

---

## Estructura del Directorio

```
HelloWorld/
├── README.md
├── images/
└── HolaMundo/    # Parpadeo del LED de las tres formas
```

La carpeta `HolaMundo` es un proyecto creado con **STM32CubeIDE**, listo para su importación.

**Siguiente guía**: [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md), para leer un botón.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
