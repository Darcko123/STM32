# Interrupciones Externas (EXTI) en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![EXTI](https://img.shields.io/badge/Peripheral-EXTI-orange)](https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armcortexm4-32b-mcus-stmicroelectronics.pdf)

Guía para que un **STM32** reaccione a un botón en el momento en que se pulsa, sin tener que consultarlo continuamente. Para ello usa una **interrupción externa**.

---

## Índice

- [Interrupciones Externas (EXTI) en STM32](#interrupciones-externas-exti-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es una Interrupción?](#qué-es-una-interrupción)
    - [Los Flancos que Detecta el EXTI](#los-flancos-que-detecta-el-exti)
    - [Líneas EXTI y Pines GPIO](#líneas-exti-y-pines-gpio)
    - [Vectores de Interrupción en el NVIC](#vectores-de-interrupción-en-el-nvic)
    - [Polling o Interrupción](#polling-o-interrupción)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración de los Pines EXTI](#2-configuración-de-los-pines-exti)
    - [3. Habilitar las Interrupciones en el NVIC](#3-habilitar-las-interrupciones-en-el-nvic)
    - [4. Configuración de los LEDs](#4-configuración-de-los-leds)
    - [5. Generar el Código](#5-generar-el-código)
    - [6. Conexiones Físicas](#6-conexiones-físicas)
  - [Ejemplo: Dos Botones con Interrupciones](#ejemplo-dos-botones-con-interrupciones)
    - [1. Código Generado por STM32CubeIDE](#1-código-generado-por-stm32cubeide)
    - [2. Callback Básico (Sin Anti-Rebote)](#2-callback-básico-sin-anti-rebote)
    - [3. Callback con Anti-Rebote](#3-callback-con-anti-rebote)
    - [4. Procesamiento Diferido con Banderas](#4-procesamiento-diferido-con-banderas)
    - [5. Detalles de `HAL_GPIO_EXTI_Callback()`](#5-detalles-de-hal_gpio_exti_callback)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

En la guía [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md), el programa pregunta una y otra vez si el botón está pulsado. Aquí ocurre al revés: el hardware vigila el pin y **avisa** al programa cuando cambia. Mientras tanto, el bucle principal queda libre.

El ejemplo usa dos botones:

| Botón | LED que cambia |
| --- | --- |
| **KEY**, integrado en la Black Pill (`PA0`) | LED integrado (`PC13`) |
| Botón externo (`PB12`) | LED externo (`PB10`) |

**Antes de empezar** conviene haber completado el [Blink](/PerifericosBasicos/HelloWorld/README.md) y la guía de [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md), que explica las resistencias *pull*, los flancos y el rebote.

---

## Conceptos Básicos

### ¿Qué es una Interrupción?

Una **interrupción** es un aviso del hardware que detiene el programa un momento, ejecuta una función y lo deja continuar donde estaba. Es como el timbre de una casa: no hace falta mirar la puerta cada minuto, porque el timbre avisa cuando llega alguien.

```
Programa principal:  ──────────┐              ┌──────────>
                               │              │
Interrupción:                  └── función ───┘
                               ▲
                         se pulsa el botón
```

En el aviso participan tres piezas:

1. **EXTI** (*External Interrupt/Event Controller*): vigila el pin y detecta el flanco.
2. **NVIC** (*Nested Vectored Interrupt Controller*): decide qué interrupción se atiende y con qué prioridad. Si la interrupción no está habilitada aquí, no llega al programa.
3. **ISR** (*Interrupt Service Routine*): la función que se ejecuta. La genera STM32CubeIDE y termina llamando a un **callback**, la función que usted escribe.

### Los Flancos que Detecta el EXTI

Al configurar un pin se elige qué cambio debe generar la interrupción:

| Modo | Se dispara cuando... |
|------|----------------------|
| Rising edge (subida) | La señal pasa de `LOW` a `HIGH` |
| Falling edge (bajada) | La señal pasa de `HIGH` a `LOW` |
| Rising/Falling edge (ambos) | Ocurre cualquiera de los dos flancos |

### Líneas EXTI y Pines GPIO

El EXTI tiene varias entradas, llamadas **líneas**. Las líneas **0 a 15** corresponden a los pines, y el número de línea es el **número de pin**, sin importar el puerto:

| Línea EXTI | Pines que pueden usarla |
|------------|-------------------------|
| EXTI0 | `PA0`, `PB0`, `PC0`, ... |
| EXTI1 | `PA1`, `PB1`, `PC1`, ... |
| ... | ... |
| EXTI15 | `PA15`, `PB15`, `PC15`, ... |

> [!WARNING]
> Cada línea sólo puede estar asociada a **un puerto a la vez**. Por ejemplo, no es posible usar `PA0` y `PB0` como interrupciones externas simultáneamente, ya que ambos comparten la línea `EXTI0`. STM32CubeIDE marcará el conflicto en el *pinout*.

### Vectores de Interrupción en el NVIC

Un **vector** es la entrada del NVIC que corresponde a una interrupción: cada uno se habilita por separado y tiene su propia ISR. No todas las líneas tienen uno propio:

| Vector (IRQ) | Líneas | Tipo |
|--------------|--------|------|
| `EXTI0_IRQn` | 0 | Dedicado |
| `EXTI1_IRQn` | 1 | Dedicado |
| `EXTI2_IRQn` | 2 | Dedicado |
| `EXTI3_IRQn` | 3 | Dedicado |
| `EXTI4_IRQn` | 4 | Dedicado |
| `EXTI9_5_IRQn` | 5 – 9 | Compartido |
| `EXTI15_10_IRQn` | 10 – 15 | Compartido |

En los vectores compartidos, una misma ISR atiende varias líneas. La HAL averigua qué pin fue y se lo indica al callback en el argumento `GPIO_Pin`.

Por eso `PA0` usará `EXTI0_IRQn` y `PB12`, `EXTI15_10_IRQn`.

### Polling o Interrupción

Consultar el pin una y otra vez se llama ***polling*** (sondeo). Esta es la diferencia:

| Aspecto | Polling | Interrupción (EXTI) |
|---------|---------|---------------------|
| Uso de CPU | Lee el pin continuamente | Sólo actúa cuando hay un flanco |
| Tiempo de reacción | Depende de lo que haga el `while(1)` | Menos de un microsegundo hasta entrar en la ISR |
| Eventos breves | Pueden perderse | Se capturan por hardware |
| Complejidad | Baja | Requiere cuidar variables compartidas y la duración de la ISR |

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **1 botón/pulsador** externo.
- **1 LED** y **1 resistencia de 330 Ω**.
- Protoboard y cables.

> [!TIP]
> El botón **KEY** y el LED de `PC13` ya vienen en la Black Pill. Para probar sólo esa parte no hace falta ningún componente externo.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas.

### 1. Crear un Nuevo Proyecto

Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj a 100 MHz. En esta guía se llama `EXTI`.

### 2. Configuración de los Pines EXTI

En `Pinout & Configuration`, haga clic sobre cada pin y seleccione el modo `GPIO_EXTIx`:

- `PA0` → `GPIO_EXTI0`
- `PB12` → `GPIO_EXTI12`

Después, en `System Core` > `GPIO`, configure cada pin de la siguiente manera:

| Parámetro | **PA0 (KEY)** | **PB12 (Botón externo)** |
|-----------|---------------|--------------------------|
| **GPIO mode** | External Interrupt Mode with Falling edge trigger detection | External Interrupt Mode with Rising edge trigger detection |
| **GPIO Pull-up/Pull-down** | Pull-up | Pull-down |
| **User Label** | `KEY` | `BTN_EXT` |

`User Label` es un nombre para el pin. STM32CubeIDE crea con él las constantes `KEY_Pin` y `BTN_EXT_Pin`, que se usan en el código.

> [!NOTE]
> El botón KEY de la Black Pill conecta `PA0` a **GND** al presionarse, por eso se usa **Pull-Up** y **flanco de bajada**.
> El botón externo se conecta a **3.3 V** (igual que en [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md)), por eso se usa **Pull-Down** y **flanco de subida**.

### 3. Habilitar las Interrupciones en el NVIC

Configurar el pin como EXTI **no basta**: también hay que habilitar su vector en el NVIC.

En `System Core` > `NVIC` (o en la pestaña `NVIC` dentro de `GPIO`), habilite:

| NVIC Interrupt Table | Enabled | Preemption Priority |
|----------------------|---------|---------------------|
| EXTI line0 interrupt | ✅ | 0 |
| EXTI line[15:10] interrupts | ✅ | 0 |

> [!TIP]
> La **prioridad** decide qué interrupción se atiende primero si coinciden varias. Un número **menor** significa **mayor** prioridad. En este ejemplo basta con conservar el valor predeterminado, `0`.

### 4. Configuración de los LEDs

- `PC13` → `GPIO_Output` (LED integrado, **activo en bajo**).
- `PB10` → `GPIO_Output` (LED externo).

Conserve los demás valores predeterminados. En `PC13`, cambie `GPIO output level` a **High** para que el LED integrado empiece apagado.

### 5. Generar el Código

Haga clic en el icono del engranaje amarillo para generar el código base.

![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 6. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| Elemento | Pin GPIO | Conexión |
|----------|----------|----------|
| Botón KEY | PA0 | Integrado en la placa |
| LED integrado | PC13 | Integrado en la placa |
| Botón externo | PB12 | Un terminal a `PB12` y el otro a `3.3V` |
| LED externo | PB10 | `PB10` → resistencia de 330 Ω → pata larga (ánodo) del LED; pata corta (cátodo) → `GND` |

---

## Ejemplo: Dos Botones con Interrupciones

El proyecto de esta carpeta contiene el [callback con anti-rebote](#3-callback-con-anti-rebote). Las otras dos versiones son para comparar: use **una sola** a la vez, porque las tres definen la misma función.

El código se escribe en `Core/Src/main.c`. Los comentarios `USER CODE` ya existen en `main.c`: pegue cada parte **entre** ellos, sin repetirlos ([dónde colocar el código](/PerifericosBasicos/HelloWorld/README.md#dónde-colocar-el-código)). Si un bloque incluye el `while (1)` entero, sustituya con él el que ya existe, desde `USER CODE BEGIN WHILE` hasta `USER CODE END 3`. Sin el callback, el programa compila, pero los botones no hacen nada.

### 1. Código Generado por STM32CubeIDE

STM32CubeIDE genera automáticamente la configuración de los pines en `MX_GPIO_Init()` y las funciones de interrupción (ISR) en `stm32f4xx_it.c`. **No es necesario modificar estos archivos**, pero conviene entender qué hacen:

```C
/* main.c → MX_GPIO_Init() */
GPIO_InitStruct.Pin = KEY_Pin;
GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
GPIO_InitStruct.Pull = GPIO_PULLUP;
HAL_GPIO_Init(KEY_GPIO_Port, &GPIO_InitStruct);

GPIO_InitStruct.Pin = BTN_EXT_Pin;
GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
GPIO_InitStruct.Pull = GPIO_PULLDOWN;
HAL_GPIO_Init(BTN_EXT_GPIO_Port, &GPIO_InitStruct);

/* EXTI interrupt init*/
HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
HAL_NVIC_EnableIRQ(EXTI0_IRQn);

HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
```

```C
/* stm32f4xx_it.c */
void EXTI0_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(KEY_Pin);
}

void EXTI15_10_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(BTN_EXT_Pin);
}
```

Esto es lo que ocurre al pulsar el botón KEY:

```
Flanco en PA0 ──> EXTI ──> NVIC ──> EXTI0_IRQHandler() ──> HAL_GPIO_EXTI_Callback(KEY_Pin)
                (hardware)           (código generado)        (código escrito por usted)
```

Entre medias, `HAL_GPIO_EXTI_IRQHandler()` marca el aviso como atendido; si no, la interrupción se repetiría sin parar.

### 2. Callback Básico (Sin Anti-Rebote)

La forma más simple: alternar el LED directamente desde la interrupción.

```C
/* USER CODE BEGIN 4 */

/**
  * @brief  Callback ejecutado cuando una línea EXTI detecta un flanco.
  * @param  GPIO_Pin: pin que generó la interrupción.
  * @retval None
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == KEY_Pin)
	{
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	}

	if(GPIO_Pin == BTN_EXT_Pin)
	{
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_10);
	}
}
/* USER CODE END 4 */
```

> [!WARNING]
> Los botones mecánicos **rebotan**: una sola pulsación genera varios flancos en pocos milisegundos y, por lo tanto, varias interrupciones. Con este código el LED puede alternar varias veces y quedar en un estado aleatorio.

### 3. Callback con Anti-Rebote

Se guarda el instante de la última pulsación válida, en milisegundos, y se ignoran los flancos que llegan en los 50 ms siguientes. [`HAL_GetTick()`](/PerifericosBasicos/ButtonToggleLed/README.md#medir-el-tiempo-con-hal_gettick) devuelve el instante actual.

```C
/* USER CODE BEGIN PD */
#define DEBOUNCE_MS 50
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static uint32_t lastKeyTick = 0;
static uint32_t lastBtnTick = 0;
/* USER CODE END PV */

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	uint32_t now = HAL_GetTick();

	if(GPIO_Pin == KEY_Pin && (now - lastKeyTick) > DEBOUNCE_MS)
	{
		lastKeyTick = now;
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
	}

	if(GPIO_Pin == BTN_EXT_Pin && (now - lastBtnTick) > DEBOUNCE_MS)
	{
		lastBtnTick = now;
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_10);
	}
}
/* USER CODE END 4 */
```

> [!TIP]
> `DEBOUNCE_MS` depende del botón. Entre 20 ms y 50 ms funciona para la mayoría de los pulsadores; si el LED sigue alternando de más, aumente el valor.

### 4. Procesamiento Diferido con Banderas

Cuando la tarea a ejecutar es más pesada (enviar por UART, actualizar una pantalla, escribir en memoria), lo recomendable es que la interrupción **sólo marque una bandera** y que el `while(1)` haga el trabajo. Así la ISR dura muy poco y no bloquea otras interrupciones.

```C
/* USER CODE BEGIN PD */
#define DEBOUNCE_MS 50
/* USER CODE END PD */

/* USER CODE BEGIN PV */
static volatile uint8_t keyPressed = 0;
static volatile uint8_t btnPressed = 0;
static uint32_t lastKeyTick = 0;
static uint32_t lastBtnTick = 0;
/* USER CODE END PV */

/* USER CODE BEGIN WHILE */
while (1)
{
	if(keyPressed)
	{
		keyPressed = 0;
		HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
		// Aquí puede ir cualquier tarea larga
	}

	if(btnPressed)
	{
		btnPressed = 0;
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_10);
	}
	/* USER CODE END WHILE */

	/* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	uint32_t now = HAL_GetTick();

	if(GPIO_Pin == KEY_Pin && (now - lastKeyTick) > DEBOUNCE_MS)
	{
		lastKeyTick = now;
		keyPressed = 1;
	}

	if(GPIO_Pin == BTN_EXT_Pin && (now - lastBtnTick) > DEBOUNCE_MS)
	{
		lastBtnTick = now;
		btnPressed = 1;
	}
}
/* USER CODE END 4 */
```

> [!IMPORTANT]
> Las variables que se modifican dentro de una interrupción y se leen en el `while(1)` **deben declararse `volatile`**. De lo contrario, el compilador puede optimizar la lectura y el programa principal nunca verá el cambio.

### 5. Detalles de `HAL_GPIO_EXTI_Callback()`

```C
void HAL_GPIO_EXTI_Callback(
   uint16_t GPIO_Pin    // Pin que generó la interrupción (GPIO_PIN_0 ... GPIO_PIN_15)
);
```

- La HAL incluye una versión vacía, marcada como `__weak` (débil). Al escribir la suya en `main.c`, el compilador usa la de usted.
- Existe **un único callback para todas las líneas EXTI**; se distingue el origen comparando `GPIO_Pin`.
- Recibe sólo el **número de pin**, no el puerto. Esto no genera ambigüedad porque cada línea sólo puede estar asociada a un puerto a la vez.

> [!NOTE]
> En familias más recientes (STM32G0, STM32L5, STM32U5, etc.) la HAL separa los flancos en dos callbacks: `HAL_GPIO_EXTI_Rising_Callback()` y `HAL_GPIO_EXTI_Falling_Callback()`. En STM32F1 y STM32F4 se usa el callback único descrito aquí.

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa). Con el callback con anti-rebote:

- Cada pulsación del botón **KEY** cambia el LED integrado.
- Cada pulsación del botón externo cambia el LED externo.

El LED cambia al **pulsar**, y el `while (1)` está vacío.

---

## Para Practicar

1. Pruebe el callback sin anti-rebote y pulse muchas veces. ¿El LED falla alguna vez?
2. Añada `HAL_Delay(3000);` en el `while (1)`. ¿Los botones siguen respondiendo al instante? Pruebe lo mismo con la versión de banderas y compare.
3. Cambie `PB12` a **flanco de bajada**. ¿Cuándo cambia ahora el LED?

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| No ocurre nada al pulsar | El vector no está habilitado | Las dos casillas del [NVIC](#3-habilitar-las-interrupciones-en-el-nvic) |
| Un botón funciona y el otro no | Pin, *pull* o flanco equivocados | [Configuración de los pines](#2-configuración-de-los-pines-exti) y conexiones |
| El LED cambia varias veces por pulsación | Rebote | Usar el anti-rebote o aumentar `DEBOUNCE_MS` |
| El LED cambia también al soltar | Los contactos rebotan al separarse, y el anti-rebote ya terminó | Aumentar `DEBOUNCE_MS` no basta: añada a la condición de KEY `&& HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET`, y a la del botón externo, `&& HAL_GPIO_ReadPin(BTN_EXT_GPIO_Port, BTN_EXT_Pin) == GPIO_PIN_SET`. Así sólo cuenta si está pulsado |
| El LED cambia sin tocar el botón | El pin está al aire | `Pull-down` en `PB12` y código generado de nuevo |
| El programa se queda bloqueado al pulsar | Hay un `HAL_Delay()` en el callback | Quitarlo y usar una bandera |
| `KEY_Pin` no está declarado | Falta el `User Label` | Escribirlo y generar el código de nuevo |

---

## Consideraciones Importantes

- **El callback debe ser breve.** Para tareas largas, use el patrón de banderas.
- **Nunca use `HAL_Delay()` en una interrupción.** Esa función espera a que avance el contador de milisegundos, que también depende de una interrupción (el **SysTick**). Con las prioridades de esta guía, el SysTick no puede interrumpir al callback: el contador no avanza y el programa queda bloqueado para siempre.
- **Un botón mecánico siempre necesita anti-rebote**, por software o con un filtro en el circuito.
- **Declare `volatile`** toda variable que la interrupción cambie y el bucle principal lea.
- **Una línea, un puerto.** No repita el número de pin entre las entradas que usen EXTI.

La siguiente guía usa interrupciones que no vienen de un pin, sino del tiempo: [TimerInterrupt](/PerifericosBasicos/TimerInterrupt/README.md).

---

## Estructura del Directorio

```
EXTI/
├── README.md
└── EXTI/               # Dos botones con interrupciones y anti-rebote
```

La carpeta interior es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
