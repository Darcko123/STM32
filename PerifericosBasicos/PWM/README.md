# Modulación por Ancho de Pulso (PWM) en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![PWM](https://img.shields.io/badge/Peripheral-PWM-orange)](https://es.wikipedia.org/wiki/Modulaci%C3%B3n_por_ancho_de_pulsos)

Guía para variar el brillo de un LED y mover servomotores con una señal **PWM** (*Pulse Width Modulation*, modulación por ancho de pulso), generada por un timer del **STM32**.

---

## Índice

- [Modulación por Ancho de Pulso (PWM) en STM32](#modulación-por-ancho-de-pulso-pwm-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Conceptos Básicos](#conceptos-básicos)
    - [Frecuencia y ciclo de trabajo](#frecuencia-y-ciclo-de-trabajo)
    - [Cómo genera el PWM un timer](#cómo-genera-el-pwm-un-timer)
  - [PWM en STM32](#pwm-en-stm32)
    - [Elección del timer y de los pines](#elección-del-timer-y-de-los-pines)
    - [PWM mode 1 o PWM mode 2](#pwm-mode-1-o-pwm-mode-2)
    - [Actualizar el ciclo de trabajo sin pulsos defectuosos](#actualizar-el-ciclo-de-trabajo-sin-pulsos-defectuosos)
  - [Cálculo de los Parámetros](#cálculo-de-los-parámetros)
    - [a) Frecuencia](#a-frecuencia)
    - [b) Resolución](#b-resolución)
    - [c) Ciclo de trabajo del LED](#c-ciclo-de-trabajo-del-led)
    - [d) Ángulo del servomotor](#d-ángulo-del-servomotor)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del TIM2](#2-configuración-del-tim2)
    - [3. Generar el Código](#3-generar-el-código)
    - [4. Conexiones Físicas](#4-conexiones-físicas)
  - [Ejemplo 1: Brillo de un LED](#ejemplo-1-brillo-de-un-led)
    - [Código de `PWM_LED`](#código-de-pwm_led)
    - [Explicación de `PWM_LED`](#explicación-de-pwm_led)
  - [Ejemplo 2: Control de Servomotores](#ejemplo-2-control-de-servomotores)
    - [Código de `PWM_Servo`](#código-de-pwm_servo)
    - [Explicación de `PWM_Servo`](#explicación-de-pwm_servo)
    - [Calibrar el servo](#calibrar-el-servo)
  - [Cargar el Programa en la Placa](#cargar-el-programa-en-la-placa)
  - [Resultado](#resultado)
    - [Verificación con osciloscopio](#verificación-con-osciloscopio)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Adaptar los Ejemplos a Otro STM32](#adaptar-los-ejemplos-a-otro-stm32)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Próximas Implementaciones](#próximas-implementaciones)
  - [Referencias](#referencias)
  - [Licencia](#licencia)

---

## Descripción General

Un pin digital sólo puede estar encendido o apagado. Con PWM se enciende y se apaga muy deprisa, y lo que cambia es **cuánto tiempo pasa encendido**. Así, un LED puede brillar a medias y un servomotor sabe a qué ángulo debe ir.

El timer cambia el pin por hardware: una vez arrancado, la señal sigue saliendo sin que la CPU intervenga.

La guía incluye dos ejemplos:

- **Brillo de un LED** (`PWM_LED`): PWM a 1 kHz. El LED se enciende y se apaga de forma gradual.
- **Control de dos servomotores** (`PWM_Servo`): PWM a 50 Hz. Se mueven a 0°, 90° y 180° en sentidos opuestos, con un solo timer.

**Antes de empezar** conviene haber completado la guía de [TimerInterrupt](/PerifericosBasicos/TimerInterrupt/README.md), donde se explican el reloj de los timers, el `Prescaler` y el `Counter Period`.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F411CEU6 (Black Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- Para `PWM_LED`: 1 LED y 1 resistencia de 330 Ω.
- Para `PWM_Servo`: 1 o 2 servomotores de 50 Hz (SG90, MG90S…) y una **fuente de 5 V** para ellos (1 A o más). Por ejemplo, un módulo de alimentación para protoboard o un cargador USB de 5 V con un adaptador de bornes.
- Protoboard y cables.
- Opcional: osciloscopio o analizador lógico para medir la señal.

---

## Conceptos Básicos

### Frecuencia y ciclo de trabajo

Una señal PWM repite siempre el mismo periodo y solo cambia el tiempo que pasa en alto:

```
          ┌─────┐              ┌─────┐
   25 %   │     │              │     │
        ──┘     └──────────────┘     └──────────────
          ┌───────────────┐    ┌───────────────┐
   75 %   │               │    │               │
        ──┘               └────┘               └────
          |<------- T -------->|
```

- **Frecuencia** ($f_{PWM} = 1/T$): cuántas veces por segundo se repite el periodo.
- **Ciclo de trabajo** (*duty cycle*, $D$): porcentaje del periodo que la señal pasa en alto.

Los dos ejemplos usan el PWM de forma distinta:

| | LED | Servomotor |
|---|---|---|
| Qué importa | El **porcentaje** en alto | La **duración** del pulso |
| Frecuencia | Cualquiera que el ojo no note (aquí, 1 kHz) | 50 Hz (un pulso cada 20 ms) |
| Efecto | Más ciclo de trabajo, más brillo | Cada ancho de pulso corresponde a un ángulo |

### Cómo genera el PWM un timer

El timer cuenta de 0 a **`ARR`** (*Auto-Reload Register*) y vuelve a empezar. Un segundo registro, **`CCR`** (*Capture/Compare Register*), marca cuándo baja la señal:

```
CNT:   0 → 1 → … → CCR → … → ARR → 0 → 1 → …
       ▲            ▲              ▲
     sube          baja           sube
Pin:   ┌────────────┐              ┌────────
     ──┘            └──────────────┘
```

- **`ARR` fija la frecuencia.** En STM32CubeIDE se llama `Counter Period`.
- **`CCR` fija el ciclo de trabajo.** En STM32CubeIDE se llama `Pulse`.

Cada timer tiene un solo contador, pero varios canales con su propio `CCR`. Por eso los canales de un mismo timer comparten frecuencia y pueden tener pulsos distintos.

---

## PWM en STM32

>[!Tip]
> Si prefiere ver primero un resultado, pase a la [preparación del proyecto](#preparación-del-proyecto) y vuelva después a esta sección y a la de los cálculos.

### Elección del timer y de los pines

Todos los timers del STM32F411 pueden generar PWM. Cambian el número de canales y el tamaño del contador:

| Timer | Canales | Contador | Bus | Notas |
|---|---|---|---|---|
| **`TIM2`**, `TIM5` | 4 | 32 bits | APB1 | Admiten periodos muy largos |
| `TIM3`, `TIM4` | 4 | 16 bits | APB1 | `ARR` máximo: 65 535 |
| `TIM1` | 4 | 16 bits | APB2 | Para motores: salidas complementarias, tiempo muerto y entrada de fallo |
| `TIM9` | 2 | 16 bits | APB2 | |
| `TIM10`, `TIM11` | 1 | 16 bits | APB2 | |

Los dos ejemplos usan **`TIM2`**:

| Ejemplo | Canal 1 (`PA0`) | Canal 2 (`PA1`) |
|---|---|---|
| `PWM_LED` | — | LED |
| `PWM_Servo` | Servo 1 | Servo 2 |

>[!Warning]
>En la Black Pill, `PA0` también es el botón **KEY**, que lo conecta a GND. **No lo pulse con el programa en marcha**: pondría en cortocircuito la salida del servo 1. `PWM_LED` usa solo `PA1` para evitar este problema.

>[!Note]
>El LED integrado (`PC13`) no está conectado a ningún canal de timer. Para variar su brillo por hardware hace falta un LED externo en un pin con salida PWM.

### PWM mode 1 o PWM mode 2

Con el contador ascendente, los dos modos producen señales opuestas:

| `Mode` | La señal está en alto mientras | Ciclo de trabajo | Al aumentar `CCR` |
|---|---|---|---|
| **`PWM mode 1`** (este tutorial) | `CNT` < `CCR` | $\frac{CCR}{ARR + 1}$ | **Sube** |
| `PWM mode 2` | `CNT` ≥ `CCR` | $1 - \frac{CCR}{ARR + 1}$ | **Baja** |

En `PWM mode 1`, los extremos no dan problemas: con `CCR` = 0 la señal siempre está en bajo, y con `CCR` mayor que `ARR`, siempre en alto.

>[!Warning]
>`CH Polarity` en `Low` también invierte la señal. Con cualquiera de los dos cambios, el brillo del LED queda al revés y un pulso de servo de 1 ms se convierte en uno de 19 ms.

### Actualizar el ciclo de trabajo sin pulsos defectuosos

Si un valor nuevo de `CCR` se aplicara al instante, podría cortar el pulso en curso o hacer que la señal volviera a subir en el mismo periodo. En un LED apenas se notaría, pero un servo recibiría un pulso que no corresponde a ningún ángulo pedido.

Para evitarlo existe la **precarga** (*Output compare preload*): el valor nuevo espera y se aplica al empezar el siguiente periodo. La HAL la activa por usted en `HAL_TIM_PWM_ConfigChannel()`, así que puede llamar a `__HAL_TIM_SET_COMPARE()` en cualquier momento.

---

## Cálculo de los Parámetros

### a) Frecuencia

`TIM2` está en el bus APB1, que funciona a 50 MHz. Como el divisor de ese bus es distinto de 1, sus timers reciben el doble: **100 MHz**.

La frecuencia del PWM depende de dos valores, `PSC` (`Prescaler`) y `ARR` (`Counter Period`):

$$f_{PWM} = \frac{f_{clk}}{(PSC + 1) \times (ARR + 1)}$$

Primero se elige cuántas cuentas tiene el periodo ($ARR + 1$) y después se despeja el `Prescaler`:

$$PSC + 1 = \frac{f_{clk}}{f_{PWM} \times (ARR + 1)}$$

Para el LED, 1000 cuentas dan pasos de 0.1 %. Para el servo, 10 000 cuentas permiten medir el pulso con precisión:

$$LED:\quad \frac{100\,000\,000}{1000 \times 1000} = 100 \qquad\qquad Servo:\quad \frac{100\,000\,000}{50 \times 10\,000} = 200$$

El `Prescaler` determina también cuánto dura cada cuenta del timer:

$$t_{cuenta} = \frac{PSC + 1}{f_{clk}}$$

| Ejemplo | $f_{PWM}$ | $PSC + 1$ | $ARR + 1$ | `Prescaler` | `Counter Period` | $t_{cuenta}$ |
|---|---|---|---|---|---|---|
| `PWM_LED` | 1 kHz | 100 | 1000 | **99** | **999** | 1 µs |
| `PWM_Servo` | 50 Hz | 200 | 10 000 | **199** | **9999** | 2 µs |

>[!Important]
>El timer cuenta desde 0, así que al `Prescaler` y al `Counter Period` se les **resta 1**. STM32CubeIDE admite la resta escrita (`100-1`), que es más fácil de leer.

### b) Resolución

$ARR + 1$ es también el número de pasos en que se puede dividir el ciclo de trabajo. Cuanto más alta es la frecuencia del PWM, menos pasos quedan:

| $f_{PWM}$ | Pasos con `PSC` = 199 (500 kHz) | Pasos con `PSC` = 99 (1 MHz) | Pasos con `PSC` = 0 (100 MHz) |
|---|---|---|---|
| 50 Hz | **10 000** (`PWM_Servo`) | 20 000 | 2 000 000 (solo `TIM2` y `TIM5`) |
| 1 kHz | 500 (0.2 %) | **1000** (0.1 %, `PWM_LED`) | 100 000 (solo `TIM2` y `TIM5`) |
| 20 kHz | 25 (4 %) | 50 (2 %) | 5000 (0.02 %) |

Para frecuencias altas, por ejemplo los 20 kHz habituales en motores de corriente continua, reduzca el `Prescaler`.

### c) Ciclo de trabajo del LED

$$CCR = \frac{D \times (ARR + 1)}{100} \qquad\Rightarrow\qquad D = 25\ \%:\quad CCR = \frac{25 \times 1000}{100} = 250$$

| Ciclo de trabajo | `CCR` | Tiempo en alto | LED |
|---|---|---|---|
| 0 % | 0 | 0 ms | Apagado |
| 25 % | 250 | 0.25 ms | Brillo bajo |
| 50 % | 500 | 0.5 ms | Brillo medio |
| 100 % | 1000 | 1 ms (todo el periodo) | Brillo máximo |

Con el 100 %, `CCR` vale 1000 y el contador solo llega a 999, así que la señal nunca baja.

### d) Ángulo del servomotor

El valor de `CCR` es el ancho del pulso dividido entre lo que dura una cuenta:

$$CCR = \frac{ancho\ de\ pulso}{t_{cuenta}} \qquad\Rightarrow\qquad 0.5\ ms:\quad CCR = \frac{500\ \mu s}{2\ \mu s} = 250$$

El resto de los ángulos sale de la recta que une los dos extremos, (0°, 250) y (180°, 1250):

$$CCR = 250 + \acute{a}ngulo \times \frac{1250 - 250}{180} \approx 250 + 5.56 \times \acute{a}ngulo$$

| Ángulo | Ancho de pulso | `CCR` | Ciclo de trabajo |
|---|---|---|---|
| 0° | 0.5 ms | 250 | 2.5 % |
| 45° | 1.0 ms | 500 | 5 % |
| 90° | 1.5 ms | 750 | 7.5 % |
| 180° | 2.5 ms | 1250 | 12.5 % |

Cada grado son unas 5.6 cuentas (11.1 µs), así que una cuenta equivale a 0.18°. Es más que suficiente para un servo de este tipo.

>[!Tip]
>En `PWM_Servo`, con `Prescaler` = `100-1` y `Counter Period` = `20000-1`, la frecuencia sigue siendo de 50 Hz, pero cada cuenta dura 1 µs. Entonces `CCR` es directamente el ancho del pulso en microsegundos: de 500 a 2500. Si lo cambia, adapte también la fórmula del código.

---

## Preparación del Proyecto

Los dos ejemplos se configuran igual. Solo cambian los canales, el `Prescaler` y el `Counter Period`.

>[!Tip]
>Los dos proyectos ya están en esta carpeta. Para usarlos sin crearlos desde cero, siga los pasos para [importar un proyecto](/PerifericosBasicos/README.md#importar-un-proyecto).

### 1. Crear un Nuevo Proyecto

Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) para crear un nuevo proyecto para el `STM32F411CEU6`, incluyendo la configuración de reloj a 100 MHz. En esta guía se llama `PWM_LED` (o `PWM_Servo`). En `Clock Configuration`, compruebe que **`APB1 Timer clocks`** marca **100 MHz**.

>[!Note]
>El Blink usa el cristal externo (HSE) como fuente del reloj, y los proyectos de esta carpeta, el oscilador interno (HSI). Los dos llegan a 100 MHz, así que los cálculos no cambian. El HSE es más preciso.

### 2. Configuración del TIM2

En `Pinout & Configuration` > `Timers` > **`TIM2`**, ajuste la sección `Mode`:

  | Campo | `PWM_LED` | `PWM_Servo` | Por qué |
  |---|---|---|---|
  | `Clock Source` | `Internal Clock` | `Internal Clock` | 100 MHz |
  | `Channel1` | `Disable` | `PWM Generation CH1` | Servo 1 |
  | `Channel2` | `PWM Generation CH2` | `PWM Generation CH2` | LED o servo 2 |

  Después, en `Parameter Settings`:

  | Campo | `PWM_LED` | `PWM_Servo` | Por qué |
  |---|---|---|---|
  | `Prescaler` | `100-1` | `200-1` | 1 µs / 2 µs por cuenta |
  | `Counter Mode` | `Up` | `Up` | Cuenta de 0 a `ARR` |
  | `Counter Period` | `1000-1` | `10000-1` | 1 kHz / 50 Hz |
  | `auto-reload preload` | `Disable` | `Disable` | La frecuencia no cambia durante el programa |

  Y en **cada canal** activo (`PWM Generation Channel x`), deje los valores predeterminados:

  | Campo | Valor | Por qué |
  |---|---|---|
  | `Mode` | `PWM mode 1` | Más `CCR`, más ancho de pulso |
  | `Pulse` | `0` | Sin pulso hasta que el programa lo cambie |
  | `Output compare preload` | `Enable` | Sin pulsos defectuosos |
  | `Fast Mode` | `Disable` | No hace falta |
  | `CH Polarity` | `High` | El pulso es el nivel alto |

  Compruebe en el *pinout* que los pines asignados son `PA1` (`TIM2_CH2`) y, en `PWM_Servo`, también `PA0` (`TIM2_CH1`).

### 3. Generar el Código

Haga clic en el icono del engranaje amarillo para generar el código base.

  ![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

  STM32CubeIDE crea en `main.c` la función `MX_TIM2_Init()`. Esta es la parte principal de la de `PWM_Servo`, resumida y con comentarios añadidos. En `PWM_LED` cambian `Prescaler` y `Period`, y solo aparece el canal 2:

  ```C
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 200-1;                       // PSC
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 10000-1;                        // ARR
  /* ... */
  HAL_TIM_PWM_Init(&htim2);
  /* ... */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;                 // PWM mode 1
  sConfigOC.Pulse = 0;                                // CCR inicial
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1);   // Activa también la precarga
  HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2);
  /* ... */
  HAL_TIM_MspPostInit(&htim2);                        // PA0 y PA1 como salidas de TIM2
  ```

  >[!Note]
  >Este código **configura** el PWM, pero no lo arranca. De eso se encarga `HAL_TIM_PWM_Start()`, que debe escribir usted.

### 4. Conexiones Físicas

**`PWM_LED`**

  ```
  PA1 ──[330 Ω]──▶|── GND      LED externo (activo en alto)
                 LED
  ```

  La pata **larga** del LED (ánodo) va hacia la resistencia y la **corta** (cátodo), a `GND`.

**`PWM_Servo`**

  | Cable del servo | Color habitual | Conexión |
  |---|---|---|
  | Señal, servo 1 | Naranja o amarillo | `PA0` |
  | Señal, servo 2 | Naranja o amarillo | `PA1` |
  | Alimentación | Rojo | `5V` de la **fuente externa** |
  | GND | Marrón o negro | `GND` de la fuente **y** `GND` de la placa |

  >[!Caution]
  >- No alimente los servos desde el pin de 3.3 V de la placa. Al arrancar consumen cientos de mA y pueden reiniciar o dañar la placa.
  >- Una los **GND** de la fuente y de la placa. Sin un GND común, el servo no reconoce la señal.
  >- Conecte a `PA0` y `PA1` solo el cable de señal, nunca los 5 V.

  La mayoría de los servos de 5 V aceptan una señal de 3.3 V. Si el suyo no responde, añada un **adaptador de niveles**: un módulo que convierte la señal de 3.3 V en una de 5 V.

---

## Ejemplo 1: Brillo de un LED

### Código de `PWM_LED`

Estas son las partes de [`main.c`](/PerifericosBasicos/PWM/PWM_LED/Core/Src/main.c) escritas a mano. El resto lo genera STM32CubeIDE.

**Constante y prototipo**, antes de `main()`:

```C
/* USER CODE BEGIN PD */
#define FADE_STEP_MS   10U   /* Tiempo en cada nivel de brillo. Hay 100 niveles por rampa */
/* USER CODE END PD */

/* USER CODE BEGIN PFP */
static void set_duty_cycle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t percent);
/* USER CODE END PFP */
```

**Arranque y bucle principal**, dentro de `main()`:

```C
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    for (uint8_t duty = 0; duty < 100; duty++)      /* Sube de 0 % a 99 % */
    {
      set_duty_cycle(&htim2, TIM_CHANNEL_2, duty);
      HAL_Delay(FADE_STEP_MS);
    }
    for (uint8_t duty = 100; duty > 0; duty--)      /* Baja de 100 % a 1 % */
    {
      set_duty_cycle(&htim2, TIM_CHANNEL_2, duty);
      HAL_Delay(FADE_STEP_MS);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

**Función de control**, después de `main()`:

```C
/* USER CODE BEGIN 4 */
/**
  * @brief  Cambia el ciclo de trabajo de un canal PWM (PWM mode 1).
  * @param  htim:    puntero al manejador del Timer.
  * @param  channel: canal del Timer (TIM_CHANNEL_x).
  * @param  percent: ciclo de trabajo, de 0 a 100. Los valores mayores se limitan a 100.
  * @retval None
  */
static void set_duty_cycle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t percent)
{
  if (percent > 100) percent = 100;

  uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim) + 1;   /* ARR + 1 = cuentas por periodo */
  __HAL_TIM_SET_COMPARE(htim, channel, period * percent / 100);
}
/* USER CODE END 4 */
```

### Explicación de `PWM_LED`

- **`HAL_TIM_PWM_Start()`** activa la salida del canal y arranca el contador. Desde ese momento la señal sale sola.
- **`set_duty_cycle()` lee el periodo del timer** con `__HAL_TIM_GET_AUTORELOAD()` en lugar de tenerlo escrito. Si cambia `Counter Period`, el código no cambia.
- **Los extremos no necesitan un caso aparte.** Con 0 % el LED está apagado del todo y con 100 %, encendido sin interrupción.
- **La CPU solo cambia el brillo.** Durante `HAL_Delay()` no hace nada y la señal sigue saliendo.
- **Cada rampa dura unos 1.1 s, no 1 s.** `HAL_Delay()` añade 1 ms para garantizar la espera mínima, así que cada nivel dura 11 ms.

>[!Tip]
>El ojo no percibe el brillo de forma lineal: el LED parece subir muy rápido al principio y apenas cambiar al final. Para un efecto más uniforme, eleve el valor al cuadrado: `set_duty_cycle(&htim2, TIM_CHANNEL_2, duty * duty / 100);`.

---

## Ejemplo 2: Control de Servomotores

### Código de `PWM_Servo`

Estas son las partes de [`main.c`](/PerifericosBasicos/PWM/PWM_Servo/Core/Src/main.c) escritas a mano. El resto lo genera STM32CubeIDE.

**Prototipo**, antes de `main()`:

```C
/* USER CODE BEGIN PFP */
void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle);
/* USER CODE END PFP */
```

**Arranque y bucle principal**, dentro de `main()`:

```C
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); ///< Inicia PWM en el canal 1 del Timer 2.
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); ///< Inicia PWM en el canal 2 del Timer 2.
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      // Posicionar el primer servomotor en 0° y el segundo en 180°
      set_servo_angle(&htim2, TIM_CHANNEL_1, 0);
      set_servo_angle(&htim2, TIM_CHANNEL_2, 180);
      HAL_Delay(1000);

      // Posicionar ambos servomotores en 90°
      set_servo_angle(&htim2, TIM_CHANNEL_1, 90);
      set_servo_angle(&htim2, TIM_CHANNEL_2, 90);
      HAL_Delay(1000);

      // Posicionar el primer servomotor en 180° y el segundo en 0°
      set_servo_angle(&htim2, TIM_CHANNEL_1, 180);
      set_servo_angle(&htim2, TIM_CHANNEL_2, 0);
      HAL_Delay(1000);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

**Función de control**, después de `main()`:

```C
/* USER CODE BEGIN 4 */
void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle)
{
    // 1. Limitar el ángulo: un pulso fuera de rango fuerza el servo contra su tope
    if (angle > 180) angle = 180;

    // 2. Calcular el ancho del pulso, en cuentas del Timer (2 µs por cuenta)
    uint16_t pulse = (uint16_t)(5.56 * angle + 250);

    // 3. Establecer la comparación del Timer en el canal especificado
    __HAL_TIM_SET_COMPARE(htim, channel, pulse);
}
/* USER CODE END 4 */
```

### Explicación de `PWM_Servo`

- **`HAL_TIM_PWM_Start()`** activa la salida de un canal y arranca el contador. Hay que llamarla **una vez por canal**: si olvida uno, ese servo no recibe señal.
- **`set_servo_angle()`** aplica la fórmula del [apartado d](#d-ángulo-del-servomotor). El resultado se mide en cuentas de 2 µs, no en microsegundos.
- **`__HAL_TIM_SET_COMPARE()`** escribe el `CCR` del canal. El pulso nuevo empieza en el siguiente periodo, como máximo 20 ms después.
- **La función no espera a que el servo llegue.** Solo cambia el pulso; el servo tarda unas décimas de segundo en moverse. De eso se encarga `HAL_Delay(1000)`.
- **Un ángulo mayor de 180 se limita.** Sin ese límite, un valor de 255 generaría un pulso de 3.3 ms, que empuja el servo contra su tope mecánico, donde se calienta y puede dañarse.

### Calibrar el servo

Los extremos de 0.5 y 2.5 ms son habituales, pero **no todos los servos los alcanzan**. Algunos llegan a su tope antes.

1. Empiece con un margen prudente, de 1 a 2 ms. En cuentas son 500 y 1000, así que la pendiente es (1000 − 500) / 180 = 2.78:
   ```C
   uint16_t pulse = (uint16_t)(2.78 * angle + 500);
   ```
2. Amplíe cada extremo en pasos de 25 cuentas (50 µs), recalcule la pendiente y observe el servo en 0° y en 180°.
3. Si zumba, vibra o se calienta en un extremo, está forzando el tope. Retroceda un paso.

>[!Note]
>El oscilador interno (HSI) tiene una precisión típica de ±1 %, y el pulso se desvía en la misma proporción. En un pulso de 2.5 ms son 25 µs, unos 2°. Si lo necesita más exacto, use el HSE.

---

## Cargar el Programa en la Placa

Conecte el ST-Link V2 y siga los pasos del [Blink](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa).

>[!Note]
>En `PWM_Servo`, los servos se mueven **en cuanto termina la grabación** o se reinicia la placa. Deje libre su recorrido antes de grabar.

>[!Tip]
>Con el programa detenido en el depurador, abra `Window` > `Show View` > `SFRs` y busque `TIM2`. `PSC` y `ARR` deben valer `99` y `999` en `PWM_LED`, y `199` y `9999` en `PWM_Servo`. `CCR1` y `CCR2` muestran el valor de comparación de cada canal.

---

## Resultado

**`PWM_LED`**
- El LED se enciende poco a poco durante 1.1 s y se apaga durante otro tanto, de forma continua.
- En `PA1` se mide una señal de unos 1 kHz cuyo ancho cambia sin parar.

**`PWM_Servo`**, con un paso por segundo:

| Paso | Servo 1 (`PA0`) | Servo 2 (`PA1`) |
|---|---|---|
| 1 | 0° (0.5 ms) | 180° (2.5 ms) |
| 2 | 90° (1.5 ms) | 90° (1.5 ms) |
| 3 | 180° (2.5 ms) | 0° (0.5 ms) |

### Verificación con osciloscopio

Estas capturas son de `PWM_Servo`. La frecuencia se mantiene cerca de 50 Hz y solo cambia el ancho del pulso.

**Posición a 0° (`CCR` = 250)**

![Señal PWM para 0°](/PerifericosBasicos/PWM/images/0Degrees.jpg)

**Posición a 180° (`CCR` = 1250)**

![Señal PWM para 180°](/PerifericosBasicos/PWM/images/180Degrees.jpg)

| Medida | Teoría, 0° | Captura, 0° | Teoría, 180° | Captura, 180° |
|---|---|---|---|---|
| Frecuencia | 50 Hz | 50.1 Hz | 50 Hz | 50.2 Hz |
| Periodo | 20 ms | 19.9 ms | 20 ms | 19.9 ms |
| Ancho de pulso | 0.5 ms | 0.44 ms | 2.5 ms | 2.44 ms |
| Ciclo de trabajo | 2.5 % | 2 % | 12.5 % | 12 % |

El ancho se midió con los cursores (`T`, arriba a la izquierda), que se colocan a mano. El valor `F` que aparece junto a ellos es la inversa de esa medida, no la frecuencia de la señal. Con 2 ms por división, unas centésimas de milisegundo de diferencia son normales. Para medirlo mejor, amplíe el pulso con una escala de tiempo menor.

---

## Para Practicar

1. En `PWM_LED`, cambie `FADE_STEP_MS` a `30U`. ¿Qué ocurre con el parpadeo gradual?
2. Deje el LED fijo al 10 % y compárelo con el 50 % y el 100 %. ¿El brillo parece proporcional?
3. Cambie el `Prescaler` de `PWM_LED` a `10000-1` y genere el código de nuevo. La frecuencia baja a 10 Hz: ¿por qué ahora se ve parpadear?
4. En `PWM_Servo`, añada una parada en 45° entre 0° y 90°.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
|---|---|---|
| No hay señal en el pin | El canal no se arrancó, o el pin es otro | `HAL_TIM_PWM_Start()` y el *pinout* |
| El LED está siempre encendido o apagado | LED al revés, o ciclo de trabajo fijo | Polaridad del LED y que el programa no esté detenido |
| El brillo va al revés de lo esperado | LED conectado a 3.3 V en lugar de a GND, o señal invertida | Conexión del LED, `PWM mode 1` y `CH Polarity` en `High` |
| Funciona un servo y el otro no | Falta arrancar su canal | Una llamada a `HAL_TIM_PWM_Start()` por canal |
| El servo no se mueve ni hace fuerza | Falta la alimentación o el GND común | Fuente de 5 V y GND |
| El servo no se mueve, pero la señal es correcta | No reconoce los 3.3 V | Adaptador de niveles |
| El servo vibra o se mueve a tirones | Alimentación insuficiente | Fuente de 5 V de 1 A o más |
| El servo zumba en un extremo | Fuerza su tope mecánico | [Calibrar el servo](#calibrar-el-servo) |
| La placa se reinicia al mover los servos | Cae la tensión por su consumo | Alimentación separada para los servos |
| El servo 1 pierde la señal al pulsar KEY | El botón conecta `PA0` a GND | No pulsarlo, o cambiar de pin |
| La frecuencia no es la esperada | Reloj, `Prescaler` o `Counter Period` incorrectos | `APB1 Timer clocks` y [apartado a](#a-frecuencia) |
| El pulso del servo está invertido | Modo o polaridad | `PWM mode 1` y `CH Polarity` en `High` |

---

## Consideraciones Importantes

- **El pin lo controla el timer, no el GPIO.** Los pines del PWM están en modo *Alternate Function*: los maneja un periférico, en este caso `TIM2`. `HAL_GPIO_WritePin()` no tiene efecto sobre ellos.
- **No hay interrupciones.** El hardware sube y baja la señal al comparar el contador con `CCR`. `HAL_Delay()` detiene el programa, pero no la señal.
- **El LED no se ve parpadear a 1 kHz.** Se enciende y se apaga mil veces por segundo, y el ojo percibe la media.
- **Los dos servos comparten timer.** Necesitan la misma frecuencia (50 Hz) y cada uno tiene su propio `CCR`.
- **Los servos no se mueven al arrancar el PWM.** `Pulse` vale 0, así que no hay pulsos hasta la primera llamada a `set_servo_angle()`.
- **La frecuencia se cambia con cuidado.** Si quiere variar `ARR` con el programa en marcha, active antes `auto-reload preload`. Sin esa opción, si el contador ya pasó del nuevo `ARR`, sigue hasta el final de sus 32 bits: a 500 kHz son más de dos horas sin un periodo nuevo.

---

## Adaptar los Ejemplos a Otro STM32

Con otro reloj solo hay que recalcular el `Prescaler`. Si mantiene el mismo `Counter Period`, cada cuenta sigue durando lo mismo y **el código no cambia**.

Por ejemplo, los timers del STM32F103 funcionan a 72 MHz:

$$LED:\quad \frac{72\,000\,000}{1000 \times 1000} = 72 \qquad\qquad Servo:\quad \frac{72\,000\,000}{50 \times 10\,000} = 144$$

| | STM32F411 | STM32F103 |
|---|---|---|
| Reloj de `TIM2` | 100 MHz | 72 MHz |
| `Prescaler` de `PWM_LED` | `100-1` | `72-1` |
| `Prescaler` de `PWM_Servo` | `200-1` | `144-1` |
| `Counter Period` | `1000-1` / `10000-1` | Los mismos |

Si cambia de timer o de canal, sustituya también `&htim2` y `TIM_CHANNEL_x` en el código.

---

## Estructura del Directorio

```
PWM/
├── README.md
├── images/                  # Capturas del osciloscopio
├── PWM_LED/                 # Proyecto de STM32CubeIDE: brillo de un LED a 1 kHz
│   ├── Core/Src/main.c      # Código del ejemplo
│   └── PWM_LED.ioc          # Configuración del timer y del pin
└── PWM_Servo/               # Proyecto de STM32CubeIDE: dos servomotores a 50 Hz
    ├── Core/Src/main.c      # Código del ejemplo
    └── PWM_Servo.ioc        # Configuración del timer y de los pines
```

---

## Próximas Implementaciones

- **Movimiento suave**: avanzar el servo grado a grado desde la interrupción de un timer, sin bloquear el `while (1)`.
- **Motor de corriente continua**: PWM a 20 kHz con un puente H.

Para mover el servo con un potenciómetro, siga con el ejemplo [ServomotorPotentiometer](/PerifericosBasicos/ServomotorPotentiometer/README.md).

---

## Referencias

- [STM32F411: hoja de datos y manual de referencia (RM0383)](https://www.st.com/en/microcontrollers-microprocessors/stm32f411ce.html), capítulo *General-purpose timers (TIM2 to TIM5)*, sección *PWM mode*.
- [AN5067: precisión del oscilador interno de los STM32](https://www.st.com/resource/en/application_note/dm00425536-how-to-optimize-stm32-mcus-internal-rc-oscillator-accuracy-stmicroelectronics.pdf).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
