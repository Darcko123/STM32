# Interrupción por Timer en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![TIM](https://img.shields.io/badge/Peripheral-TIM-orange)](https://es.wikipedia.org/wiki/Temporizador)

Guía para ejecutar código **cada cierto tiempo** con un timer del **STM32**, sin detener el programa. Tres LEDs parpadean a la vez, cada uno a su ritmo, con el bucle principal vacío.

---

## Índice

- [Interrupción por Timer en STM32](#interrupción-por-timer-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es un Timer?](#qué-es-un-timer)
    - [`Prescaler` y `Counter Period`](#prescaler-y-counter-period)
    - [¿Por Qué se Resta 1?](#por-qué-se-resta-1)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Comprobar el Reloj de los Timers](#2-comprobar-el-reloj-de-los-timers)
    - [3. Calcular el `Prescaler` y el `Counter Period`](#3-calcular-el-prescaler-y-el-counter-period)
    - [4. Configuración de los Timers](#4-configuración-de-los-timers)
    - [5. Configuración de los LEDs](#5-configuración-de-los-leds)
    - [6. Generar el Código](#6-generar-el-código)
    - [7. Conexiones Físicas](#7-conexiones-físicas)
  - [Ejemplo: Tres LEDs a Distinto Ritmo](#ejemplo-tres-leds-a-distinto-ritmo)
    - [Código del Ejemplo](#código-del-ejemplo)
    - [Explicación del Código](#explicación-del-código)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Licencia](#licencia)

---

## Descripción General

En el [Blink](/PerifericosBasicos/HelloWorld/README.md), `HAL_Delay` detiene el programa entre un cambio del LED y el siguiente. Con un LED no importa, pero con tres LEDs a ritmos distintos ya resulta difícil de organizar.

Aquí se encarga el hardware: tres **timers** miden el tiempo por su cuenta y avisan al programa cuando se cumple. Cada aviso cambia un LED:

| Timer | LED | El LED cambia cada | Parpadeo completo |
| --- | --- | --- | --- |
| `TIM2` | LED 1 (`PB12`) | 200 ms | 400 ms |
| `TIM3` | LED 2 (`PB13`) | 500 ms | 1 s |
| `TIM4` | LED 3 (`PB14`) | 750 ms | 1.5 s |

Un parpadeo completo dura el **doble** que el aviso: un aviso enciende el LED y el siguiente lo apaga.

**Antes de empezar** conviene haber completado el [Blink](/PerifericosBasicos/HelloWorld/README.md) y conocer las interrupciones, explicadas en la guía de [EXTI](/PerifericosBasicos/EXTI/README.md#conceptos-básicos).

---

## Conceptos Básicos

### ¿Qué es un Timer?

Un **timer** es un contador del hardware. Suma 1 a cada pulso de un reloj hasta llegar al valor máximo que se le indique; entonces vuelve a 0 y empieza de nuevo. Lo hace solo, sin ocupar a la CPU.

```
Contador
  máximo ─      ╱|      ╱|      ╱|
              ╱  |    ╱  |    ╱  |
            ╱    |  ╱    |  ╱    |
       0 ─╱      |╱      |╱      |
                 ▲       ▲       ▲
               aviso   aviso   aviso     (interrupción)
```

Cada vuelta a 0 se llama **desbordamiento** (*overflow*) y puede generar una **interrupción**: el programa se detiene un momento, ejecuta una función y continúa donde estaba.

### `Prescaler` y `Counter Period`

El reloj de estos timers es de 100 MHz: cien millones de pulsos por segundo. Es demasiado rápido para contar medio segundo con comodidad, así que el tiempo se ajusta con dos valores:

- **`Prescaler`**: divide el reloj para que el contador avance más despacio.
- **`Counter Period`**: número en el que el contador vuelve a 0. También se llama **ARR** (*Auto-Reload Register*).

```
100 MHz ──> [ Prescaler: ÷ 10000 ] ──> 10 000 cuentas/s ──> [ Counter Period: 2000 cuentas ] ──> aviso cada 200 ms
              cada cuenta dura 0.1 ms                         2000 × 0.1 ms = 200 ms
```

### ¿Por Qué se Resta 1?

El contador empieza en **0**. Para dar 2000 cuentas va de 0 a **1999**, así que en `Counter Period` se escribe `2000 - 1`. Con el `Prescaler` ocurre lo mismo: 0 significa «dividir entre 1» y 9999, «dividir entre 10 000».

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **3 LEDs** de cualquier color.
- **3 resistencias de 330 Ω**. Sirve cualquier valor entre 220 Ω y 470 Ω.
- Protoboard y cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas.

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj a 100 MHz. En esta guía se llama `TimerInterrupt`.

### 2. Comprobar el Reloj de los Timers
El cálculo depende de la frecuencia que recibe cada timer. En `Clock Configuration`, compruebe que **`APB1 Timer clocks`** marca **100 MHz**:

![Timer Clocks](/PerifericosBasicos/TimerInterrupt/images/TimerClocks.png)

Se mira ese valor porque `TIM2`, `TIM3` y `TIM4` están conectados al bus **APB1**, un camino interno que une los periféricos con la CPU. Ese bus funciona a 50 MHz, pero sus timers reciben el doble.

>[!Note]
> Para saber a qué bus pertenece un timer en otro modelo, consulte el diagrama de bloques de su hoja de datos. Este es un fragmento del diagrama del STM32F411. La marca `32b` o `16b` indica el tamaño del contador:
>
> ![Bus de Datos](/PerifericosBasicos/TimerInterrupt/images/BusDatos.png)

### 3. Calcular el `Prescaler` y el `Counter Period`

El tiempo entre avisos es:

$$T = \frac{(Prescaler + 1) \times (CounterPeriod + 1)}{F_{clk}}$$

Donde $F_{clk}$ es la frecuencia del timer: 100 000 000 Hz.

Hay dos valores que elegir y una sola ecuación, así que se fija uno. Un `Prescaler + 1` de **10 000** es cómodo, porque cada cuenta dura un tiempo redondo:

$$\frac{10\,000}{100\,000\,000\ Hz} = 0.0001\ s = 0.1\ ms$$

Después basta con dividir el tiempo deseado entre 0.1 ms:

| Timer | Tiempo deseado | Cuentas (`Counter Period + 1`) | `Prescaler` | `Counter Period` |
| --- | --- | --- | --- | --- |
| `TIM2` | 200 ms | 200 / 0.1 = 2000 | `10000-1` | `2000-1` |
| `TIM3` | 500 ms | 500 / 0.1 = 5000 | `10000-1` | `5000-1` |
| `TIM4` | 750 ms | 750 / 0.1 = 7500 | `10000-1` | `7500-1` |

>[!Important]
> El `Prescaler` admite como máximo 65 535 en todos los timers. El `Counter Period`, también, salvo en `TIM2` y `TIM5`, que tienen un contador de 32 bits. Si el resultado no cabe, aumente el `Prescaler`.

### 4. Configuración de los Timers
Repita estos pasos con `TIM2`, `TIM3` y `TIM4`:

1. Acceda a `Pinout & Configuration` > `Timers` y seleccione el timer.
2. Active el **reloj interno**. En `TIM2`, elija `Internal Clock` en la lista `Clock Source`. En `TIM3` y `TIM4` no hay lista: marque la casilla `Internal Clock`.
3. En `Parameter Settings`, escriba el `Prescaler` y el `Counter Period` de la tabla anterior. STM32CubeIDE admite la resta escrita (`2000-1`). Deje `Counter Mode` en `Up`.
4. En la pestaña **`NVIC Settings`**, marque la casilla **`TIMx global interrupt`**.

>[!Warning]
> No olvide el último paso en **ninguno** de los tres. Sin esa casilla, el timer cuenta, pero el aviso no llega al programa y el LED no cambia. El **NVIC** es la parte del microcontrolador que gestiona las interrupciones.

### 5. Configuración de los LEDs
Configure `PB12`, `PB13` y `PB14` como `GPIO_Output` y conserve los valores predeterminados. El *pinout* debe quedar así:

![Pinout](/PerifericosBasicos/TimerInterrupt/images/Pinout.png)

La imagen incluye también `PC13`, que este ejemplo no usa, y los pines del cristal (`RCC_OSC_IN` y `RCC_OSC_OUT`), que aparecen al habilitar el HSE.

### 6. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 7. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación. Cada LED lleva su propia resistencia:

| LED | Conexión |
| --- | --- |
| LED 1 | `PB12` → resistencia de 330 Ω → pata larga (ánodo) del LED; pata corta (cátodo) → `GND` |
| LED 2 | `PB13` → resistencia de 330 Ω → pata larga del LED; pata corta → `GND` |
| LED 3 | `PB14` → resistencia de 330 Ω → pata larga del LED; pata corta → `GND` |

---

## Ejemplo: Tres LEDs a Distinto Ritmo

### Código del Ejemplo

Sólo hay que escribir dos partes en `main.c`; el resto lo genera STM32CubeIDE. Los comentarios `USER CODE` ya existen en `main.c`: pegue cada parte **entre** ellos, sin repetirlos ([dónde colocar el código](/PerifericosBasicos/HelloWorld/README.md#dónde-colocar-el-código)).

**1. Arrancar los timers**, dentro de `main()`:

```C
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start_IT(&htim2);    // Inicia TIM2 en modo interrupción

  HAL_TIM_Base_Start_IT(&htim3);    // Inicia TIM3 en modo interrupción

  HAL_TIM_Base_Start_IT(&htim4);    // Inicia TIM4 en modo interrupción
  /* USER CODE END 2 */
```

El `while (1)` queda vacío.

**2. Responder a los avisos**, en la sección `USER CODE BEGIN 4`, hacia el final del archivo:

```C
/* USER CODE BEGIN 4 */

/**
  * @brief  Callback ejecutado cuando un Timer genera una interrupción.
  * @param  htim: puntero al manejador del Timer que generó la interrupción.
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim -> Instance == TIM2)
	{
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_12);
	}

	if(htim -> Instance == TIM3)
	{
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_13);
	}

	if(htim -> Instance == TIM4)
	{
		HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14);
	}
}
/* USER CODE END 4 */
```

### Explicación del Código

- **`htim2`, `htim3` y `htim4`** son los *handles* (manejadores): variables que representan a cada timer. STM32CubeIDE las crea.
- **`HAL_TIM_Base_Start_IT(&htim2)`** pone en marcha el contador y activa su interrupción. La configuración generada prepara el timer, pero **no lo arranca**. `_IT` viene de *interrupt*: la función `HAL_TIM_Base_Start`, sin `_IT`, cuenta pero no avisa.
- **`HAL_TIM_PeriodElapsedCallback`** es un **callback**: una función que usted escribe y que la HAL llama cuando un timer termina su cuenta. No hay que llamarla desde el programa, y el nombre debe ser exactamente ese.
- **`htim->Instance`** indica qué timer avisó. Hace falta porque los tres comparten el mismo callback.

Esto es lo que ocurre en cada aviso:

```
TIM2 termina su cuenta ──> NVIC ──> TIM2_IRQHandler()  ──> HAL_TIM_PeriodElapsedCallback() ──> cambia el LED 1
      (hardware)                    (código generado)            (código escrito por usted)
```

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa). Los tres LEDs parpadean a la vez, cada uno a su ritmo. En 3 segundos:

- El LED 1 cambia 15 veces: es el más rápido.
- El LED 2 cambia 6 veces.
- El LED 3 cambia 4 veces: es el más lento.

---

## Para Practicar

1. Haga que el LED 1 cambie cada segundo. ¿Qué `Counter Period` necesita?
2. Añada `HAL_Delay(5000);` dentro del `while (1)`. ¿Afecta al parpadeo? ¿Por qué?
3. Consiga los tres ritmos con **un solo** timer: configúrelo para avisar cada 50 ms y cuente los avisos con una variable.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| Los tres LEDs se quedan apagados | Los timers no arrancan, o el callback tiene otro nombre | Las llamadas a `HAL_TIM_Base_Start_IT` y el nombre exacto `HAL_TIM_PeriodElapsedCallback` |
| Un LED no cambia y los demás sí | Su interrupción no está habilitada, o el LED está al revés | `NVIC Settings` de ese timer y polaridad del LED |
| Los tiempos no coinciden | El reloj no es de 100 MHz | `APB1 Timer clocks` en `Clock Configuration` |
| STM32CubeIDE marca un valor en rojo | No cabe en 16 bits | `Counter Period` menor que 65 536, o un `Prescaler` mayor |

---

## Consideraciones Importantes

- **El callback debe ser breve.** Mientras se ejecuta, el bucle principal está detenido. Para tareas largas, active una variable en el callback y haga el trabajo en el `while (1)`, como se explica en la [guía de EXTI](/PerifericosBasicos/EXTI/README.md#4-procesamiento-diferido-con-banderas).
- **No use `HAL_Delay` dentro del callback.** El programa puede quedarse bloqueado para siempre.
- **Declare `volatile` las variables** que el callback cambie y el `while (1)` lea.
- **En otro STM32 cambia el reloj.** En un STM32F103 los timers funcionan a **72 MHz**. Con un `Prescaler` de `7200-1`, cada cuenta vuelve a durar 0.1 ms y los `Counter Period` de esta guía sirven sin cambios.

El siguiente paso es usar el timer para controlar un pin directamente, sin interrupciones: la guía de [PWM](/PerifericosBasicos/PWM/README.md).

---

## Estructura del Directorio

```
TimerInterrupt/
├── README.md
├── images/
└── TimerInterrupt/     # Tres LEDs a distinto ritmo
```

La carpeta interior es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
