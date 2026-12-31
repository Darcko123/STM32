# Teclado Matricial en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F103-blue)](https://www.st.com/en/microcontrollers-microprocessors/stm32f1-series.html)
[![GPIO](https://img.shields.io/badge/Peripheral-GPIO-orange)](https://es.wikipedia.org/wiki/GPIO)

Guía para leer un **teclado matricial 4x4** con un **STM32** y mostrar en una terminal serie la tecla pulsada. Combina entradas, salidas y [UART](/PerifericosBasicos/UART/README.md).

---

## Índice

- [Teclado Matricial en STM32](#teclado-matricial-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Cómo es un Teclado por Dentro?](#cómo-es-un-teclado-por-dentro)
    - [El Escaneo por Filas](#el-escaneo-por-filas)
    - [Rebote y Repetición](#rebote-y-repetición)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración de los Pines](#2-configuración-de-los-pines)
    - [3. Configuración del USART1](#3-configuración-del-usart1)
    - [4. Generar el Código](#4-generar-el-código)
    - [5. Conexiones Físicas](#5-conexiones-físicas)
  - [Ejemplo: Mostrar la Tecla Pulsada](#ejemplo-mostrar-la-tecla-pulsada)
    - [Definiciones y Variables](#definiciones-y-variables)
    - [Bucle Principal](#bucle-principal)
    - [La Función `Read_Keypad`](#la-función-read_keypad)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

Conectar 16 botones por separado requeriría 16 pines. Un teclado matricial los organiza en filas y columnas y sólo necesita **8**. A cambio, el programa debe recorrer las filas para averiguar qué tecla se pulsó.

**Antes de empezar** conviene haber completado:

- [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto, generar el código y cargarlo en la placa.
- [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md): entradas, resistencias pull-up y anti-rebote.
- [UART](/PerifericosBasicos/UART/README.md): los resultados se muestran en una terminal serie.

---

## Conceptos Básicos

### ¿Cómo es un Teclado por Dentro?

Cada tecla está en el cruce de una fila y una columna. Al pulsarla, **une eléctricamente** esa fila con esa columna:

```
          C1    C2    C3    C4
           |     |     |     |
  R1 ─────[1]───[2]───[3]───[A]
  R2 ─────[4]───[5]───[6]───[B]
  R3 ─────[7]───[8]───[9]───[C]
  R4 ─────[*]───[0]───[#]───[D]
```

Los nombres vienen del inglés: `R` de *row* (fila) y `C` de *column* (columna).

- Las **filas** son **salidas** del STM32 de tipo ***open-drain***: sólo pueden poner la fila en bajo o dejarla **libre**, sin conectarla a 3.3 V. Cuando el código escribe un nivel alto en una fila, la deja libre.
- Las **columnas** son **entradas** con resistencia **pull-up**: valen 1 mientras no se pulse nada.

### El Escaneo por Filas

El programa pone **una sola fila en bajo** y lee las cuatro columnas. Si alguna está en bajo, es porque una tecla la une con esa fila. Por ejemplo, al pulsar el `6`:

| Fila en bajo | C1 | C2 | C3 | C4 | Conclusión |
| :---: | :---: | :---: | :---: | :---: | --- |
| R1 | 1 | 1 | 1 | 1 | Nada en esta fila |
| **R2** | 1 | 1 | **0** | 1 | Fila 2, columna 3: tecla **`6`** |

Con el resultado se busca el carácter en una tabla. El recorrido completo tarda unos milisegundos, así que parece instantáneo.

### Rebote y Repetición

- **Rebote**: como en cualquier [botón](/PerifericosBasicos/ButtonToggleLed/README.md#el-rebote), los contactos vibran unos milisegundos al pulsar. Tras aceptar una tecla, el programa no vuelve a leer durante 50 ms.
- **Repetición**: si mantiene una tecla pulsada, se acepta de nuevo cada 200 ms aproximadamente, como en el teclado de una computadora.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F103C8T6 (Blue Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **Teclado matricial 4x4** de 8 pines.
- **Convertidor TTL a USB**, para ver los resultados en una terminal serie.
- Protoboard y cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas. La placa es una Blue Pill: compruebe antes la posición de [sus puentes](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103).

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) con [los cambios para la Blue Pill](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103): microcontrolador `STM32F103C8T6`, HSE de 8 MHz y reloj a 72 MHz. En esta guía se llama `Matrix_Keypad`.

### 2. Configuración de los Pines
En `Pinout & Configuration`, haga clic en cada pin y seleccione su modo. Después, haga clic derecho sobre él, elija `Enter User Label` y escriba su etiqueta:

| Pin | Modo | Etiqueta |
| --- | --- | :---: |
| `PA0` | `GPIO_Input` | `C4` |
| `PA1` | `GPIO_Input` | `C3` |
| `PA2` | `GPIO_Input` | `C2` |
| `PA3` | `GPIO_Input` | `C1` |
| `PA4` | `GPIO_Output` | `R4` |
| `PA5` | `GPIO_Output` | `R3` |
| `PA6` | `GPIO_Output` | `R2` |
| `PA7` | `GPIO_Output` | `R1` |

>[!Important]
> Escriba las etiquetas exactamente así. STM32CubeMX crea con ellas los nombres que usa el código: de `C1` salen `C1_GPIO_Port` (el puerto) y `C1_Pin` (el pin).

Después, en `System Core` > `GPIO`, seleccione cada una de las **cuatro entradas** y cambie `GPIO Pull-up/Pull-down` a **Pull-up**:

![Pullup_Pines](/PerifericosBasicos/MatrixKeypad/images/PullUpPines.png)

Por último, seleccione cada una de las **cuatro salidas** (`PA4` a `PA7`) y cambie `GPIO mode` a **Output Open Drain**. La imagen anterior es previa a este cambio y todavía muestra `Output Push Pull`.

>[!Warning]
> No omita este paso. Con `Output Push Pull`, pulsar dos teclas de la misma columna provoca un cortocircuito entre dos pines ([explicación](#consideraciones-importantes)).

### 3. Configuración del USART1
Configure el `USART1` en modo `Asynchronous` a 115200 baudios, tal como se describe en la [guía de UART](/PerifericosBasicos/UART/README.md#2-configuración-del-usart1).

El *pinout* queda así:

![Pinout](/PerifericosBasicos/MatrixKeypad/images/Pinout.png)

### 4. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

El ejemplo usa [ANSII_Codes.h](/Librerias/ANSII_Codes/ANSII_Codes.h), un archivo con códigos para controlar la terminal. En el proyecto de este repositorio ya está enlazado; si crea el suyo, cópielo en `Core/Inc`.

### 5. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación. En la mayoría de los teclados, visto de frente y con el cable hacia abajo, los pines siguen este orden de izquierda a derecha:

| Pin del teclado | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| --- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| Señal | R1 | R2 | R3 | R4 | C1 | C2 | C3 | C4 |
| STM32F103 | `PA7` | `PA6` | `PA5` | `PA4` | `PA3` | `PA2` | `PA1` | `PA0` |

Con ese orden, el teclado se conecta directamente a los ocho pines seguidos de la Blue Pill:

![Conexion_Fisica](/PerifericosBasicos/MatrixKeypad/images/Conections.png)

| STM32F103 | TTL |
| --------- | --- |
| `PA9` TX  | RX  |
| `PA10` RX | TX  |
| `GND`     | GND |

---

## Ejemplo: Mostrar la Tecla Pulsada

A continuación se explican las partes principales. El código completo está en [`main.c`](/PerifericosBasicos/MatrixKeypad/Matrix_Keypad/Core/Src/main.c).

Lo más sencillo es [importar el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto). Si parte de uno nuevo, copie de ese archivo el contenido de estas secciones en las mismas secciones del suyo:

| Sección | Contenido |
| --- | --- |
| `USER CODE BEGIN Includes`, `PD` y `PV` | Las definiciones y variables |
| `USER CODE BEGIN PFP` | El prototipo `char Read_Keypad(void);` |
| `USER CODE BEGIN 2` | El envío del primer `KEY = ` |
| `USER CODE BEGIN WHILE` | El bucle principal |
| `USER CODE BEGIN 4` | La función `Read_Keypad` completa |

### Definiciones y Variables

```C
/* USER CODE BEGIN Includes */
#include "stdio.h"         // snprintf()
#include "string.h"        // strlen()
#include "ANSII_Codes.h"   // CLEAR_LINE
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
#define DEBOUNCE_TIME       50      // Tiempo mínimo entre lecturas de teclas
#define KEY_REPEAT_TIME     200     // Tiempo antes de permitir la repetición de la misma tecla
#define KEY_RELEASE_TIME    500     // Tiempo sin pulsaciones antes de olvidar la última tecla
#define KEY_DISPLAY_TIME    2000    // Tiempo que la tecla permanece visible en la terminal

// Limpia la línea actual de la terminal y escribe el prompt
#define PROMPT              "\r" CLEAR_LINE "KEY = "
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static uint32_t lastKeyTime = 0;    // Instante de la última tecla aceptada
static char lastKey = 0;            // Última tecla aceptada

char pressedKey;                    // Tecla encontrada durante el escaneo
char keyPressed;                    // Tecla que devuelve Read_Keypad()
char buffer[20];                    // Texto que se envía por UART

static uint32_t lastShownTime = 0;  // Instante en que se mostró la última tecla
static uint8_t keyShown = 0;        // 1 si hay una tecla visible en la terminal
/* USER CODE END PV */
```

Todos los tiempos están en milisegundos. `PROMPT` une tres textos: `\r` vuelve al inicio de la línea, `CLEAR_LINE` la borra y `KEY = ` es lo que se ve.

### Bucle Principal

Pregunta una y otra vez qué tecla hay pulsada. `Read_Keypad()` devuelve su carácter, o `0` si no hay ninguna:

```C
  while (1)
  {
    keyPressed = Read_Keypad();

    if (keyPressed != 0)
    {
      // Hay una tecla: mostrarla
      snprintf(buffer, sizeof(buffer), PROMPT "%c", keyPressed);
      HAL_UART_Transmit(&huart1, (uint8_t*)buffer, strlen(buffer), 1000);

      lastShownTime = HAL_GetTick();
      keyShown = 1;
    }
    else if (keyShown && (HAL_GetTick() - lastShownTime) > KEY_DISPLAY_TIME)
    {
      // Pasaron 2 s sin teclas nuevas: borrar la que se mostraba (una única vez)
      HAL_UART_Transmit(&huart1, (uint8_t*)PROMPT, strlen(PROMPT), 1000);
      keyShown = 0;
    }

    HAL_Delay(10);
  }
```

### La Función `Read_Keypad`

Es la que hace el [escaneo](#el-escaneo-por-filas). Primero define la tabla de teclas y los pines de cada fila y columna:

```C
  char keyMap[4][4] =
  {
    {'1', '2', '3', 'A'},   // Fila 1
    {'4', '5', '6', 'B'},   // Fila 2
    {'7', '8', '9', 'C'},   // Fila 3
    {'*', '0', '#', 'D'}    // Fila 4
  };
  uint16_t rowPins[4] = { R1_Pin, R2_Pin, R3_Pin, R4_Pin };
  /* ... y lo mismo para rowPorts, colPorts y colPins */
```

Guardar los pines en arreglos permite recorrerlos con un `for`. Esta es una versión **resumida** del recorrido, para entenderlo; no la copie, porque le faltan partes. Antes de empezar, la función pone todas las filas en alto, es decir, las deja libres:

```C
  // 1. Tras una tecla aceptada, no leer durante 50 ms (anti-rebote)
  if ((currentTime - lastKeyTime) < DEBOUNCE_TIME) { return 0; }

  for (int row = 0; row < 4; row++)
  {
    // 2. Poner en bajo sólo esta fila y esperar a que la señal se estabilice
    HAL_GPIO_WritePin(rowPorts[row], rowPins[row], GPIO_PIN_RESET);
    HAL_Delay(1);

    for (int col = 0; col < 4; col++)
    {
      // 3. Una columna en bajo indica que hay una tecla pulsada en este cruce
      if (HAL_GPIO_ReadPin(colPorts[col], colPins[col]) == GPIO_PIN_RESET)
      {
        pressedKey = keyMap[row][col];

        // 4. Aceptarla si es distinta de la anterior o si ya pasaron 200 ms
        if (pressedKey != lastKey || (currentTime - lastKeyTime) > KEY_REPEAT_TIME)
        {
          lastKey = pressedKey;
          lastKeyTime = currentTime;
          /* ... devolver todas las filas a nivel alto ... */
          return pressedKey;
        }
      }
    }

    // 5. Devolver la fila a nivel alto antes de pasar a la siguiente
    HAL_GPIO_WritePin(rowPorts[row], rowPins[row], GPIO_PIN_SET);
  }
```

Al final, si pasaron más de 500 ms desde la última tecla aceptada (`KEY_RELEASE_TIME`), se olvida esa tecla. Con los tiempos de este ejemplo no cambia nada, porque la misma tecla ya se acepta de nuevo a los 200 ms; sólo importa si `KEY_REPEAT_TIME` es mayor que `KEY_RELEASE_TIME`. La función devuelve `0`.

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa) y abra una terminal serie a **115200 baudios, 8N1**. Al pulsar una tecla verá:

![Resultado](/PerifericosBasicos/MatrixKeypad/images/Result.png)

A los 2 segundos la tecla se borra y queda sólo `KEY = `, a la espera de la siguiente.

---

## Para Practicar

1. Cambie los caracteres de `keyMap` y compruebe que la terminal muestra los nuevos.
2. Cambie `KEY_DISPLAY_TIME` a `5000`. ¿Cuánto tarda ahora en borrarse la tecla?
3. Configure `PC13` como `GPIO_Output`, encienda su LED al pulsar `A` y apáguelo al pulsar `B`. Se enciende con nivel bajo, así que cambie su `GPIO output level` a `High` para que empiece apagado.
4. Guarde las últimas cuatro teclas en un arreglo y compárelas con una clave. Cuidado: una pulsación de más de 200 ms cuenta dos veces. Guarde una tecla nueva sólo si antes `Read_Keypad()` devolvió `0` durante un rato.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| La terminal no muestra nada, o muestra caracteres extraños | Configuración del puerto serie | 115200 baudios, TX/RX cruzados y GND común |
| Aparecen teclas sin pulsar nada | Columnas sin pull-up | `Pull-up` en `PA0` a `PA3` y código generado de nuevo |
| Se muestra otra tecla, siempre la misma | Cables en otro orden | Orden de los pines del teclado: puede ser distinto en su modelo |
| No responde una fila o una columna completa | Cable suelto | La conexión de esa fila o columna |
| Aparecen símbolos como `[2K` en la terminal | La terminal no admite códigos ANSI | Use PuTTY, minicom o similar |
| Error al compilar: `R1_Pin undeclared` | Faltan las etiquetas | [Configuración de los pines](#2-configuración-de-los-pines) |

---

## Consideraciones Importantes

>[!Warning]
> **Las filas deben ser `Output Open Drain`.** Dos teclas pulsadas en la misma columna unen sus dos filas. Con salidas *push-pull*, una estaría a 3.3 V y la otra a 0 V: un cortocircuito que puede dañar los pines. Con *open-drain*, la fila que no se está leyendo queda libre y no hay conflicto.

- **Está pensado para pulsar una tecla a la vez.** Con dos, la terminal alterna entre ambas. Con tres que formen las esquinas de un rectángulo, también aparece la cuarta sin haberla pulsado; se evita con un diodo por tecla.
- **El escaneo es bloqueante.** Cada fila espera al menos 1 ms, así que recorrer el teclado tarda entre 4 y 8 ms.
- **Funciona con otros tamaños.** Para un teclado 4x3, reduzca las columnas de los arreglos y del `for`.

---

## Estructura del Directorio

```
MatrixKeypad/
├── README.md
├── images/
└── Matrix_Keypad/    # Escaneo del teclado y salida por UART
```

La carpeta `Matrix_Keypad` es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
