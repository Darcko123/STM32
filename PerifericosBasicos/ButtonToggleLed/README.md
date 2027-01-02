# Lectura de un Botón en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![GPIO](https://img.shields.io/badge/Peripheral-GPIO-orange)](https://es.wikipedia.org/wiki/GPIO)

Guía para leer un **botón** con un **STM32** y controlar LEDs con él. Empieza con la lectura más simple y la mejora paso a paso, hasta distinguir una pulsación corta de una larga.

---

## Índice

- [Lectura de un Botón en STM32](#lectura-de-un-botón-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [Entrada Digital y Pull-Down](#entrada-digital-y-pull-down)
    - [El Rebote](#el-rebote)
    - [Nivel y Flanco](#nivel-y-flanco)
    - [Medir el Tiempo con `HAL_GetTick`](#medir-el-tiempo-con-hal_gettick)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del Botón](#2-configuración-del-botón)
    - [3. Configuración de los LEDs](#3-configuración-de-los-leds)
    - [4. Generar el Código](#4-generar-el-código)
    - [5. Conexiones Físicas](#5-conexiones-físicas)
  - [Ejemplo: Cuatro Formas de Leer el Botón](#ejemplo-cuatro-formas-de-leer-el-botón)
    - [Forma 1: Lectura Básica](#forma-1-lectura-básica)
    - [Forma 2: Anti-Rebote por Tiempo](#forma-2-anti-rebote-por-tiempo)
    - [Forma 3: Detección de Flanco](#forma-3-detección-de-flanco)
    - [Forma 4: Pulsación Corta y Larga](#forma-4-pulsación-corta-y-larga)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

Leer un botón parece trivial, pero tiene dos dificultades: el contacto metálico **rebota** y el programa puede leer **muchas veces** una sola pulsación. Las cuatro formas de esta guía resuelven esos problemas poco a poco:

| Forma | Qué hace | Limitación |
| --- | --- | --- |
| 1. Lectura básica | Cambia el LED si el botón está pulsado | El LED sigue cambiando mientras lo mantiene pulsado |
| 2. Anti-rebote | Ignora los rebotes | La misma |
| 3. Detección de flanco | Un cambio por cada pulsación | No mide cuánto dura |
| 4. Pulsación corta y larga | Una acción distinta según la duración | Actúa al **soltar** el botón |

**Antes de empezar** conviene haber completado el [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto, generar el código y cargarlo en la placa.

---

## Conceptos Básicos

### Entrada Digital y Pull-Down

Un pin configurado como **entrada** sólo distingue dos niveles: **alto** (cerca de 3.3 V) y **bajo** (cerca de 0 V).

El botón de esta guía une el pin con 3.3 V al pulsarlo. Pero, sin pulsar, el pin queda **al aire**: no está conectado a nada y su lectura cambia al azar. Para evitarlo se añade una **resistencia pull-down**, que lo lleva suavemente a GND:

```
3.3 V ──[ botón ]──┬── PB10
                   │
              [ pull-down ]
                   │
                  GND
```

| Botón | Nivel de `PB10` | `HAL_GPIO_ReadPin` devuelve |
| --- | --- | --- |
| Sin pulsar | Bajo: lo fija la pull-down | `GPIO_PIN_RESET` |
| Pulsado | Alto: conectado a 3.3 V | `GPIO_PIN_SET` |

El STM32 ya tiene estas resistencias dentro, y se activan al configurar el pin. Una **pull-up** hace lo contrario: lleva el pin a 3.3 V, y el botón debe conectarlo a GND.

### El Rebote

Al pulsar un botón, sus contactos metálicos chocan y se separan varias veces antes de quedar quietos. Durante unos milisegundos, el pin recibe varios cambios en lugar de uno:

```
Lo que se espera:      ______|‾‾‾‾‾‾‾‾‾‾‾‾‾‾

Lo que llega al pin:   ______|‾|_|‾‾|_|‾‾‾‾‾
                             <-- rebote -->
```

Al programa le parecen varias pulsaciones. El **anti-rebote** (*debounce*) consiste en ignorar lo que ocurra durante ese tiempo. Con 50 ms basta para la mayoría de los botones.

### Nivel y Flanco

- **Nivel**: cómo está el pin **ahora** (alto o bajo).
- **Flanco**: el **momento** en que cambia. Si pasa de bajo a alto es un flanco de **subida**; de alto a bajo, de **bajada**.

En esta guía, el flanco de subida es «se acaba de pulsar» y el de bajada, «se acaba de soltar». Para detectarlos, el programa compara la lectura actual con la anterior.

### Medir el Tiempo con `HAL_GetTick`

`HAL_GetTick()` devuelve los **milisegundos** transcurridos desde el arranque. Con dos lecturas se mide una duración sin detener el programa:

```C
uint32_t start = HAL_GetTick();
/* ... */
uint32_t elapsed = HAL_GetTick() - start;   /* Milisegundos transcurridos */
```

La HAL lo prepara al arrancar: no hay que configurar nada. El contador vuelve a 0 tras unos 49.7 días, pero la resta sigue dando el resultado correcto si se usan variables `uint32_t`.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **1 botón/pulsador**.
- **1 LED** y **1 resistencia de 330 Ω**, para la forma 4.
- Protoboard y cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas.

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj a 100 MHz. En esta guía se llama `ButtonToggleLed`.

### 2. Configuración del Botón
- En `Pinout & Configuration`, haga clic en el pin `PB10` y seleccione `GPIO_Input`.
- Vaya a `System Core` > `GPIO`, seleccione `PB10` en la lista y cambie `GPIO Pull-up/Pull-down` a **Pull-down**.

![GPIO_Input_PullDown](/PerifericosBasicos/ButtonToggleLed/images/GPIO_Input_PullDown.png)

La imagen incluye `PC13`, que se configura en el paso siguiente.

### 3. Configuración de los LEDs
- Configure `PC13` como `GPIO_Output`. Es el LED integrado y se enciende con **nivel bajo**.
- Configure `PB12` como `GPIO_Output`. Es el LED externo y se enciende con **nivel alto**.

### 4. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 5. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| Elemento | Conexión |
| --- | --- |
| Botón | Un terminal a `PB10` y el otro a `3.3V` |
| LED externo | `PB12` → resistencia de 330 Ω → pata larga (ánodo) del LED; pata corta (cátodo) → `GND` |

![Conexion_Fisica](/PerifericosBasicos/ButtonToggleLed/images/ConexioFisica.png)

En el esquema, `MCU_Pin` es `PB10`. La resistencia de 10 kΩ es una pull-down **externa**: no hace falta, porque ya se activó la interna.

>[!Warning]
> Conecte el botón a **3.3 V**, no a 5 V.

>[!Tip]
> Los botones de 4 patas tienen las patas unidas por parejas. Si el programa lo ve siempre pulsado, gire el botón 90°.

---

## Ejemplo: Cuatro Formas de Leer el Botón

En `main.c` del proyecto están las cuatro formas. La **4** es la activa y las demás están comentadas entre `/*` y `*/`. Para probar otra, comente la activa y quite los comentarios de la que quiera usar.

El LED integrado está **encendido** al arrancar: su pin empieza en nivel bajo.

Estas son las variables que usan. No todas las formas las necesitan todas:

```C
/* USER CODE BEGIN PV */
uint8_t buttonState = 0;                    /* Lectura actual del botón */
uint8_t lastButtonState = 0;                /* Lectura anterior */
uint32_t lastButtonPress = 0;               /* Instante de la última pulsación (ms) */
uint32_t buttonPressDuration = 0;           /* Duración de la pulsación (ms) */
const uint32_t debounceDelay = 50;          /* Tiempo de anti-rebote (ms) */
const uint32_t longPressThreshold = 1000;   /* A partir de aquí la pulsación es larga (ms) */
/* USER CODE END PV */
```

Si parte de un proyecto nuevo, elija una forma, copie sólo lo que hay **entre las llaves** de su `while (1)` y péguelo en `main.c`, justo después de la `{` del `while (1)` que ya existe. Para probar otra forma, **sustituya** la anterior. Los comentarios `USER CODE` ya existen en `main.c`: pegue las variables **entre** ellos, sin repetirlos ([dónde colocar el código](/PerifericosBasicos/HelloWorld/README.md#dónde-colocar-el-código)).

### Forma 1: Lectura Básica

```C
  while (1)
  {
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET)
    {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(250);   /* Pausa para no cambiar el LED demasiadas veces */
    }
  }
```

`HAL_GPIO_ReadPin` recibe el puerto y el pin, y devuelve su nivel. `PB10` es el pin 10 del puerto B: `GPIOB, GPIO_PIN_10`. La pausa de 250 ms oculta el rebote, pero tiene dos inconvenientes: si mantiene el botón pulsado, el LED cambia cuatro veces por segundo; y, durante la pausa, el programa no puede hacer nada más.

### Forma 2: Anti-Rebote por Tiempo

En lugar de una pausa larga, se comprueba cuánto tiempo pasó desde el último cambio aceptado:

```C
  while (1)
  {
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET)
    {
      /* Aceptar el cambio sólo si pasaron más de 50 ms desde el anterior */
      if (HAL_GetTick() - lastButtonPress > debounceDelay)
      {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        lastButtonPress = HAL_GetTick();
      }
    }

    HAL_Delay(debounceDelay);
  }
```

Los rebotes ya no afectan, pero se sigue mirando el **nivel**: con el botón pulsado, el LED cambia unas 20 veces por segundo y su estado final depende de cuándo lo suelte. Esta forma sirve para acciones que deban repetirse mientras se mantiene pulsado, como subir el volumen.

### Forma 3: Detección de Flanco

Para actuar **una vez** por pulsación hay que detectar el flanco de subida: ahora está pulsado y antes no lo estaba.

```C
  while (1)
  {
    buttonState = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);

    /* Flanco de subida: el botón se acaba de pulsar */
    if (buttonState == GPIO_PIN_SET && lastButtonState == GPIO_PIN_RESET)
    {
      /* Anti-rebote: esperar y comprobar que sigue pulsado */
      HAL_Delay(debounceDelay);
      if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET)
      {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      }
    }
    lastButtonState = buttonState;   /* Recordar la lectura para la próxima vuelta */

    HAL_Delay(10);
  }
```

Aunque mantenga el botón pulsado, el LED cambia una sola vez. Es la forma recomendada para un botón normal.

### Forma 4: Pulsación Corta y Larga

Al pulsar se anota el instante; al soltar se calcula cuánto duró:

```
Pulsar ──────────────────────────────> Soltar
  │                                       │
  lastButtonPress = HAL_GetTick()         duración = HAL_GetTick() - lastButtonPress

  Menos de 1000 ms: pulsación corta  ->  cambia el LED integrado (PC13)
  1000 ms o más:    pulsación larga  ->  cambia el LED externo (PB12)
```

```C
  while (1)
  {
    buttonState = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10);

    /* Flanco de subida: se acaba de pulsar */
    if (buttonState == GPIO_PIN_SET && lastButtonState == GPIO_PIN_RESET)
    {
      lastButtonPress = HAL_GetTick();   /* Anotar el instante */
      HAL_Delay(debounceDelay);          /* Anti-rebote */
    }

    /* Flanco de bajada: se acaba de soltar */
    if (buttonState == GPIO_PIN_RESET && lastButtonState == GPIO_PIN_SET)
    {
      buttonPressDuration = HAL_GetTick() - lastButtonPress;

      if (buttonPressDuration < longPressThreshold)
      {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);   /* Pulsación corta */
      }
      else
      {
        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_12);   /* Pulsación larga */
      }
    }

    lastButtonState = buttonState;

    HAL_Delay(10);
  }
```

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa). Con la forma 4:

- Pulse y suelte enseguida: cambia el LED integrado.
- Mantenga pulsado más de un segundo y suelte: cambia el LED externo.

El LED cambia al **soltar** el botón, porque hasta entonces no se conoce la duración.

---

## Para Practicar

1. Pruebe la forma 1 y mantenga el botón pulsado. Repita con la forma 3 y compare.
2. En la forma 3, quite el `HAL_Delay(debounceDelay)` y pulse muchas veces. ¿El LED falla alguna vez? Eso es el rebote.
3. Cambie `longPressThreshold` a `2000`.
4. Conecte el botón entre `PB10` y **GND** y active la **pull-up** en lugar de la pull-down. ¿Qué comparaciones hay que invertir en el código? En las formas 3 y 4, inicie también `lastButtonState` en `1`, porque ahora el botón sin pulsar se lee en alto.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| El LED cambia solo, sin tocar el botón | El pin está al aire | `Pull-down` activada en `PB10` y código generado de nuevo |
| El LED cambia sin parar | El programa ve el botón siempre pulsado | Orientación del botón (gírelo 90°) |
| No ocurre nada al pulsar | El botón no llega a 3.3 V o está en otro pin | Conexiones de `PB10` y `3.3V` |
| A veces una pulsación cuenta como dos | Rebote más largo de lo normal | Aumentar `debounceDelay`. La forma 4 sólo filtra el rebote al pulsar; si falla al soltar, añada `HAL_Delay(debounceDelay);` al final del bloque del flanco de bajada |
| El LED externo no enciende | LED al revés o sin resistencia a `PB12` | Pata larga hacia la resistencia y pata corta a GND |

---

## Consideraciones Importantes

- **Un botón mecánico siempre necesita anti-rebote.**
- **`HAL_Delay` detiene todo el programa.** En estos ejemplos no importa, pero en un programa con más tareas conviene medir el tiempo con `HAL_GetTick`.
- **Leer el botón una y otra vez se llama *polling*** (sondeo). Si el bucle principal tarda mucho en dar una vuelta, puede perderse una pulsación breve. La guía de [EXTI](/PerifericosBasicos/EXTI/README.md) lo resuelve con interrupciones.

---

## Estructura del Directorio

```
ButtonToggleLed/
├── README.md
├── images/
└── ButtonToggleLed/    # Las cuatro formas de leer el botón
```

La carpeta interior es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
