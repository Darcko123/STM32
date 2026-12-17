# Interrupciones Externas (EXTI)

[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![EXTI](https://img.shields.io/badge/Peripheral-EXTI-orange)](https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armcortexm4-32b-mcus-stmicroelectronics.pdf)

## Tabla de contenidos
- [Interrupciones Externas (EXTI)](#interrupciones-externas-exti)
	- [Tabla de contenidos](#tabla-de-contenidos)
	- [Descripción](#descripción)
	- [Características Principales](#características-principales)
	- [Componentes Requeridos](#componentes-requeridos)
	- [¿Qué es el EXTI?](#qué-es-el-exti)
		- [Líneas EXTI y pines GPIO](#líneas-exti-y-pines-gpio)
		- [Vectores de interrupción en el NVIC](#vectores-de-interrupción-en-el-nvic)
		- [Polling vs. Interrupción](#polling-vs-interrupción)
	- [Configuración del Proyecto en STM32CubeIDE](#configuración-del-proyecto-en-stm32cubeide)
		- [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
		- [2. Configuración de los Pines EXTI](#2-configuración-de-los-pines-exti)
		- [3. Habilitar las Interrupciones en el NVIC](#3-habilitar-las-interrupciones-en-el-nvic)
		- [4. Configuración de los LEDs](#4-configuración-de-los-leds)
		- [5. Generar el Código](#5-generar-el-código)
		- [6. Conexiones Físicas](#6-conexiones-físicas)
	- [Implementación de la Interrupción](#implementación-de-la-interrupción)
		- [1. Código Generado por CubeMX](#1-código-generado-por-cubemx)
		- [2. Callback Básico (Sin Anti-Rebote)](#2-callback-básico-sin-anti-rebote)
		- [3. Callback con Anti-Rebote](#3-callback-con-anti-rebote)
		- [4. Procesamiento Diferido con Banderas](#4-procesamiento-diferido-con-banderas)
		- [Callback: `HAL_GPIO_EXTI_Callback()`](#callback-hal_gpio_exti_callback)
	- [Consideraciones Importantes](#consideraciones-importantes)
	- [Licencia](#licencia)

---

## Descripción

Este proyecto muestra cómo usar el controlador de **interrupciones externas (EXTI)** del **STM32F411CEU6 (Black Pill)** para reaccionar a eventos en pines GPIO sin necesidad de leerlos continuamente en el `while(1)`.

Se utilizan dos botones:
- El botón **KEY** integrado en la Black Pill (`PA0`), que alterna el LED integrado (`PC13`).
- Un botón externo en `PB12`, que alterna un LED externo (`PB10`).

A diferencia del ejemplo [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md), donde el botón se consulta por *polling*, aquí el hardware detecta el flanco y la CPU sólo interviene cuando realmente ocurre una pulsación.

---

## Características Principales

- ✅ Configuración de GPIO en modo **External Interrupt** (flanco de subida y de bajada).
- ✅ Uso de resistencias **Pull-Up** y **Pull-Down** internas.
- ✅ Habilitación de interrupciones en el **NVIC** y asignación de prioridades.
- ✅ Diferencia entre líneas EXTI **dedicadas** (`EXTI0`) y **compartidas** (`EXTI15_10`).
- ✅ Implementación del callback `HAL_GPIO_EXTI_Callback()` para varios pines.
- ✅ Anti-rebote por software usando `HAL_GetTick()` dentro de la interrupción.
- ✅ Patrón de **procesamiento diferido** mediante banderas `volatile`.

---

## Componentes Requeridos

- **STM32CubeIDE** – [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **1 botón/pulsador** externo.
- **1 LED** y **1 resistencia de 330 Ω**.
- Protoboard y cables.

> [!TIP]
> Si sólo quieres probar el EXTI rápidamente, el botón **KEY** y el LED de `PC13` ya vienen en la Black Pill: no necesitas ningún componente externo.

---

## ¿Qué es el EXTI?

El **EXTI** (*Extended Interrupts and Events Controller*) es el periférico que detecta flancos en señales externas y genera una petición de interrupción (o un evento) hacia el **NVIC**. Cada línea puede configurarse para detectar:

| Modo | Se dispara cuando... |
|------|----------------------|
| Rising edge | La señal pasa de `LOW` a `HIGH` |
| Falling edge | La señal pasa de `HIGH` a `LOW` |
| Rising/Falling edge | Ocurre cualquiera de los dos flancos |

### Líneas EXTI y pines GPIO

En el STM32F411 existen 23 líneas EXTI. Las líneas **0 a 15** están conectadas a los GPIO, y el número de línea corresponde al **número de pin**, sin importar el puerto:

| Línea EXTI | Pines que pueden usarla |
|------------|-------------------------|
| EXTI0 | `PA0`, `PB0`, `PC0`, ... |
| EXTI1 | `PA1`, `PB1`, `PC1`, ... |
| ... | ... |
| EXTI15 | `PA15`, `PB15`, `PC15`, ... |

El resto de líneas están conectadas a periféricos internos (PVD, alarma del RTC, *wake-up* del USB OTG, etc.).

> [!WARNING]
> Cada línea sólo puede estar asociada a **un puerto a la vez**. Por ejemplo, no es posible usar `PA0` y `PB0` como interrupciones externas simultáneamente, ya que ambos comparten la línea `EXTI0`. STM32CubeIDE marcará el conflicto en el *pinout*.

### Vectores de interrupción en el NVIC

No todas las líneas tienen un vector de interrupción propio:

| Vector (IRQ) | Líneas | Tipo |
|--------------|--------|------|
| `EXTI0_IRQn` | 0 | Dedicado |
| `EXTI1_IRQn` | 1 | Dedicado |
| `EXTI2_IRQn` | 2 | Dedicado |
| `EXTI3_IRQn` | 3 | Dedicado |
| `EXTI4_IRQn` | 4 | Dedicado |
| `EXTI9_5_IRQn` | 5 – 9 | Compartido |
| `EXTI15_10_IRQn` | 10 – 15 | Compartido |

En los vectores compartidos, una misma rutina atiende varias líneas. La HAL resuelve esto revisando el registro de pendientes y pasando el pin correspondiente al callback, por lo que en el código de usuario basta con comparar el argumento `GPIO_Pin`.

### Polling vs. Interrupción

| Aspecto | Polling | Interrupción (EXTI) |
|---------|---------|---------------------|
| Uso de CPU | Lee el pin continuamente | Sólo actúa cuando hay un flanco |
| Latencia | Depende de lo que haga el `while(1)` | Unos pocos ciclos de reloj |
| Eventos breves | Pueden perderse | Se capturan por hardware |
| Complejidad | Baja | Requiere cuidar variables compartidas y la duración de la ISR |

---

## Configuración del Proyecto en STM32CubeIDE

### 1. Crear un Nuevo Proyecto

Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md) para crear un nuevo proyecto destinado al microcontrolador `STM32F411CEU6`, incluyendo la configuración del reloj principal del sistema (HSE y PLL).

---

### 2. Configuración de los Pines EXTI

En `Pinout & Configuration`, haga clic sobre cada pin y seleccione el modo `GPIO_EXTIx`:

- `PA0` → `GPIO_EXTI0`
- `PB12` → `GPIO_EXTI12`

Después, en `System Core` → `GPIO`, configure cada pin de la siguiente manera:

| Parámetro | **PA0 (KEY)** | **PB12 (Botón externo)** |
|-----------|---------------|--------------------------|
| **GPIO mode** | External Interrupt Mode with Falling edge trigger detection | External Interrupt Mode with Rising edge trigger detection |
| **GPIO Pull-up/Pull-down** | Pull-up | Pull-down |
| **User Label** | `KEY` | `BTN_EXT` |

> [!NOTE]
> El botón KEY de la Black Pill conecta `PA0` a **GND** al presionarse, por eso se usa **Pull-Up** y **flanco de bajada**.
> El botón externo se conecta a **3.3 V** (igual que en [ButtonToggleLed](/PerifericosBasicos/ButtonToggleLed/README.md)), por eso se usa **Pull-Down** y **flanco de subida**.

---

### 3. Habilitar las Interrupciones en el NVIC

Configurar el pin como EXTI **no basta**: también hay que habilitar el vector en el NVIC.

En `System Core` → `NVIC` (o en la pestaña `NVIC` dentro de `GPIO`), habilite:

| NVIC Interrupt Table | Enabled | Preemption Priority |
|----------------------|---------|---------------------|
| EXTI line0 interrupt | ✅ | 1 |
| EXTI line[15:10] interrupts | ✅ | 1 |

> [!TIP]
> Un número de prioridad **menor** significa **mayor** prioridad. Deje el `System tick timer` con su prioridad por defecto; como la ISR sólo lee `HAL_GetTick()` y no espera con `HAL_Delay()`, no hace falta que el SysTick la interrumpa.

---

### 4. Configuración de los LEDs

- `PC13` → `GPIO_Output` (LED integrado, **activo en bajo**).
- `PB10` → `GPIO_Output` (LED externo).

Deje ambos en modo **Output Push-Pull** sin resistencias pull.

---

### 5. Generar el Código

Una vez realizada toda la configuración, haga clic en el ícono de la **llave amarilla** para generar el código base del proyecto.

![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

---

### 6. Conexiones Físicas

| Elemento | Pin GPIO | Conexión |
|----------|----------|----------|
| Botón KEY | PA0 | Integrado en la placa |
| LED integrado | PC13 | Integrado en la placa |
| Botón externo | PB12 | Un terminal → PB12, otro terminal → 3.3 V |
| LED externo | PB10 | Ánodo → PB10 → 330 Ω → Cátodo → GND |

---

## Implementación de la Interrupción

### 1. Código Generado por CubeMX

CubeMX genera automáticamente la configuración de los pines en `MX_GPIO_Init()` y los manejadores de interrupción en `stm32f4xx_it.c`. **No es necesario modificar estos archivos**, pero conviene entender qué hacen:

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
HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0);
HAL_NVIC_EnableIRQ(EXTI0_IRQn);

HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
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

`HAL_GPIO_EXTI_IRQHandler()` verifica si la línea está pendiente, **limpia la bandera de pendiente** y llama a `HAL_GPIO_EXTI_Callback()`, que es la función que implementa el usuario.

---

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

---

### 3. Callback con Anti-Rebote

Se registra el instante de la última pulsación válida y se ignoran los flancos que llegan antes de que pase el tiempo de anti-rebote.

```C
/* USER CODE BEGIN PV */
#define DEBOUNCE_MS 50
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

---

### 4. Procesamiento Diferido con Banderas

Cuando la tarea a ejecutar es más pesada (enviar por UART, actualizar una pantalla, escribir en memoria), lo recomendable es que la interrupción **sólo marque una bandera** y que el `while(1)` haga el trabajo. Así la ISR dura muy poco y no bloquea otras interrupciones.

```C
/* USER CODE BEGIN PV */
#define DEBOUNCE_MS 50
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

---

### Callback: `HAL_GPIO_EXTI_Callback()`

```C
void HAL_GPIO_EXTI_Callback(
   uint16_t GPIO_Pin    // Pin que generó la interrupción (GPIO_PIN_0 ... GPIO_PIN_15)
);
```

- La HAL la declara como `__weak`, por lo que basta con definirla en `main.c` para sobrescribirla.
- Existe **un único callback para todas las líneas EXTI**; se distingue el origen comparando `GPIO_Pin`.
- Recibe sólo el **número de pin**, no el puerto. Esto no genera ambigüedad porque cada línea sólo puede estar asociada a un puerto a la vez.

> [!NOTE]
> En familias más recientes (STM32G0, STM32L5, STM32U5, etc.) la HAL separa los flancos en dos callbacks: `HAL_GPIO_EXTI_Rising_Callback()` y `HAL_GPIO_EXTI_Falling_Callback()`. En STM32F1 y STM32F4 se usa el callback único descrito aquí.

---

## Consideraciones Importantes

1. __ISR cortas__: Mantenga el callback lo más breve posible. Para tareas largas use el patrón de banderas.
2. __Nunca use `HAL_Delay()` en una interrupción__: depende del SysTick y, si éste tiene igual o menor prioridad que la EXTI, el programa se quedará bloqueado.
3. __Anti-rebote__: Siempre filtre los rebotes de botones mecánicos, ya sea por software o con un filtro RC por hardware.
4. __`volatile`__: Toda variable compartida entre la ISR y el programa principal debe ser `volatile`.
5. __Una línea, un puerto__: Planifique los pines para no repetir números de pin entre las entradas que usen EXTI.
6. __Vectores compartidos__: Las líneas 5–9 y 10–15 comparten vector; siempre compare `GPIO_Pin` dentro del callback.
7. __Habilitar el NVIC__: Si la interrupción no se dispara, verifique que el vector esté habilitado en la pestaña `NVIC`.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
