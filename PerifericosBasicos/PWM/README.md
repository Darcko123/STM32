# Modulación por Ancho de Pulso (PWM) en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)

## Índice
- [Modulación por Ancho de Pulso (PWM) en STM32](#modulación-por-ancho-de-pulso-pwm-en-stm32)
  - [Índice](#índice)
  - [Introducción](#introducción)
  - [Características Principales](#características-principales)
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
  - [c) Ángulo del servomotor](#c-ángulo-del-servomotor)
- [Configuración del Proyecto en STM32CubeIDE](#configuración-del-proyecto-en-stm32cubeide)
  - [1. Crear el Proyecto](#1-crear-el-proyecto)
  - [2. Configurar el PWM](#2-configurar-el-pwm)
  - [3. Generar el Código](#3-generar-el-código)
  - [4. Conexiones Físicas](#4-conexiones-físicas)
- [Ejemplo: Control de Servomotores](#ejemplo-control-de-servomotores)
  - [Código de `PWM_Servo`](#código-de-pwm_servo)
  - [Explicación de `PWM_Servo`](#explicación-de-pwm_servo)
  - [Calibrar el servo](#calibrar-el-servo)
- [Cargar el Programa en la Placa](#cargar-el-programa-en-la-placa)
- [¿Por qué funciona así?](#por-qué-funciona-así)
- [Adaptar el Ejemplo a Otro STM32](#adaptar-el-ejemplo-a-otro-stm32)
- [Resultado Esperado](#resultado-esperado)
  - [Verificación con osciloscopio](#verificación-con-osciloscopio)
  - [Si algo falla](#si-algo-falla)
- [Estructura del Directorio](#estructura-del-directorio)
- [Próximas Implementaciones](#próximas-implementaciones)
- [Referencias](#referencias)
- [Licencia](#licencia)

## Introducción
Este tutorial genera señales **PWM** (*Pulse Width Modulation*) con un timer de la placa **STM32F411CEU6 (Black Pill)**. El timer cambia el pin por hardware: una vez arrancado, la señal sigue saliendo sin que la CPU intervenga.

El ejemplo, `PWM_Servo`, controla **dos servomotores** con un PWM a 50 Hz. Los mueve a 0°, 90° y 180° en sentidos opuestos, con un solo timer.

>[!Tip]
>Este tutorial parte del [TimerInterrupt](/PerifericosBasicos/TimerInterrupt/README.md), donde se explican el reloj de los timers, el `Prescaler` y el `Counter Period`. Si no lo has hecho, empieza por ahí: aquí solo se aplican las fórmulas.

## Características Principales
- ✅ Configuración de un timer en modo `PWM Generation` con STM32CubeIDE.
- ✅ Cálculo de la frecuencia, la resolución y el ancho del pulso.
- ✅ Dos canales independientes con un solo timer (`TIM2`).
- ✅ Función `set_servo_angle()`, que convierte un ángulo en un ancho de pulso.
- ✅ Cambio del pulso sincronizado con el periodo, sin pulsos defectuosos.
- ✅ Señal comprobada con osciloscopio.
- ✅ Valores para adaptarlo al STM32F103.

## Componentes Requeridos
- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html).
- Placa STM32F411CEU6 (Black Pill) o compatible.
- ST-Link V2 (programador/depurador).
- 1 o 2 servomotores de 50 Hz (SG90, MG90S…).
- Una **fuente de 5 V** para los servos (1 A o más).
- Protoboard y cables.
- Opcional: osciloscopio o analizador lógico para medir la señal.

# Conceptos Básicos

## Frecuencia y ciclo de trabajo
Una señal PWM repite siempre el mismo periodo y solo cambia el tiempo que pasa en alto:

```
          ┌─────┐              ┌─────┐
   25 %   │     │              │     │
        ──┘     └──────────────┘     └──────────────
          ┌───────────────┐    ┌───────────────┐
   75 %   │               │    │               │
        ──┘               └────┘               └────
          |<------- T ------->|
```

- **Frecuencia** ($f_{PWM} = 1/T$): cuántas veces por segundo se repite el periodo.
- **Ciclo de trabajo** (*duty cycle*, $D$): porcentaje del periodo que la señal pasa en alto.

Según lo que controles, importa una cosa u otra:

| | LED o motor de corriente continua | Servomotor |
|---|---|---|
| Qué importa | El **porcentaje** en alto | La **duración** del pulso |
| Frecuencia | Flexible: desde cientos de Hz hasta decenas de kHz | 50 Hz (un pulso cada 20 ms) |
| Efecto | Más ciclo de trabajo, más brillo o velocidad | Cada ancho de pulso corresponde a un ángulo |

## Cómo genera el PWM un timer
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

# PWM en STM32

## Elección del timer y de los pines
Todos los timers del STM32F411 pueden generar PWM. Cambian el número de canales y el tamaño del contador:

| Timer | Canales | Contador | Bus | Notas |
|---|---|---|---|---|
| **`TIM2`**, `TIM5` | 4 | 32 bits | APB1 | Admiten periodos muy largos |
| `TIM3`, `TIM4` | 4 | 16 bits | APB1 | `ARR` máximo: 65 535 |
| `TIM1` | 4 | 16 bits | APB2 | Para motores: salidas complementarias, tiempo muerto y entrada de fallo |
| `TIM9` | 2 | 16 bits | APB2 | |
| `TIM10`, `TIM11` | 1 | 16 bits | APB2 | |

Este tutorial usa **`TIM2`**, con el canal 1 en `PA0` y el canal 2 en `PA1`.

>[!Warning]
>En la Black Pill, `PA0` también es el botón **KEY**, que lo conecta a GND. **No lo pulses con el programa en marcha**: pondría en cortocircuito la salida del servo 1.

>[!Note]
>El LED integrado (`PC13`) no está conectado a ningún canal de timer. Para variar su brillo por hardware necesitas un LED externo en un pin con salida PWM.

## PWM mode 1 o PWM mode 2
Con el contador ascendente, los dos modos producen señales opuestas:

| `Mode` | La señal está en alto mientras | Ciclo de trabajo | Si aumentas `CCR` |
|---|---|---|---|
| **`PWM mode 1`** (este tutorial) | `CNT` < `CCR` | $\frac{CCR}{ARR + 1}$ | **Sube** |
| `PWM mode 2` | `CNT` ≥ `CCR` | $1 - \frac{CCR}{ARR + 1}$ | **Baja** |

En `PWM mode 1`, los extremos no dan problemas: con `CCR` = 0 la señal siempre está en bajo, y con `CCR` mayor que `ARR`, siempre en alto.

>[!Warning]
>`CH Polarity` en `Low` también invierte la señal. En un servo, cualquiera de los dos cambios convierte un pulso de 1 ms en uno de 19 ms.

## Actualizar el ciclo de trabajo sin pulsos defectuosos
Si un valor nuevo de `CCR` se aplicara al instante, podría cortar el pulso en curso o hacer que la señal volviera a subir en el mismo periodo. El servo recibiría un pulso que no corresponde a ningún ángulo pedido.

Para evitarlo existe la **precarga** (*Output compare preload*): el valor nuevo espera y se aplica al empezar el siguiente periodo. La HAL la activa por ti en `HAL_TIM_PWM_ConfigChannel()`, así que puedes llamar a `__HAL_TIM_SET_COMPARE()` en cualquier momento.

# Cálculo de los Parámetros

## a) Frecuencia
`TIM2` está en el bus APB1, que funciona a 50 MHz. Como el divisor de ese bus es distinto de 1, sus timers reciben el doble: **100 MHz**.

La frecuencia del PWM depende de dos valores, `PSC` (`Prescaler`) y `ARR` (`Counter Period`):

$$f_{PWM} = \frac{f_{clk}}{(PSC + 1) \times (ARR + 1)}$$

Un servo necesita 50 Hz. Si se eligen 10 000 cuentas por periodo ($ARR + 1$), queda:

$$PSC + 1 = \frac{f_{clk}}{f_{PWM} \times (ARR + 1)} = \frac{100\,000\,000}{50 \times 10\,000} = 200$$

Con ese divisor, cada cuenta del timer dura 2 µs:

$$t_{cuenta} = \frac{PSC + 1}{f_{clk}} = \frac{200}{100\,000\,000} = 2\ \mu s$$

| Parámetro | Valor calculado | Valor del registro |
|---|---|---|
| `Prescaler` (`PSC`) | 200 | **199** |
| `Counter Period` (`ARR`) | 10 000 | **9999** |

>[!Important]
>El timer cuenta desde 0, así que a los dos valores se les **resta 1**. STM32CubeIDE admite la resta escrita (`200-1`), que es más fácil de leer.

## b) Resolución
$ARR + 1$ es también el número de pasos en que puedes dividir el ciclo de trabajo. Cuanto más alta es la frecuencia del PWM, menos pasos quedan:

| $f_{PWM}$ | Pasos con `PSC` = 199 (500 kHz) | Pasos con `PSC` = 0 (100 MHz) |
|---|---|---|
| 50 Hz | 10 000 | 2 000 000 (solo `TIM2` y `TIM5`) |
| 1 kHz | 500 (0,2 %) | 100 000 (solo `TIM2` y `TIM5`) |
| 20 kHz | 25 (4 %) | 5000 (0,02 %) |

Para frecuencias altas, por ejemplo los 20 kHz habituales en motores de corriente continua, baja el `Prescaler`.

## c) Ángulo del servomotor
El valor de `CCR` es el ancho del pulso dividido entre lo que dura una cuenta:

$$CCR = \frac{ancho\ de\ pulso}{t_{cuenta}} \qquad\Rightarrow\qquad 0{,}5\ ms:\quad CCR = \frac{500\ \mu s}{2\ \mu s} = 250$$

El resto de los ángulos sale de la recta que une los dos extremos, (0°, 250) y (180°, 1250):

$$CCR = 250 + \acute{a}ngulo \times \frac{1250 - 250}{180} \approx 250 + 5{,}56 \times \acute{a}ngulo$$

| Ángulo | Ancho de pulso | `CCR` | Ciclo de trabajo |
|---|---|---|---|
| 0° | 0,5 ms | 250 | 2,5 % |
| 45° | 1,0 ms | 500 | 5 % |
| 90° | 1,5 ms | 750 | 7,5 % |
| 180° | 2,5 ms | 1250 | 12,5 % |

Cada grado son unas 5,6 cuentas (11,1 µs), así que una cuenta equivale a 0,18°. Es más que suficiente para un servo de este tipo.

>[!Tip]
>Con `Prescaler` = `100-1` y `Counter Period` = `20000-1`, la frecuencia sigue siendo de 50 Hz, pero cada cuenta dura 1 µs. Entonces `CCR` es directamente el ancho del pulso en microsegundos: de 500 a 2500. Si lo cambias, adapta también la fórmula del código.

# Configuración del Proyecto en STM32CubeIDE

>[!Tip]
>El proyecto ya está en esta carpeta. Para usarlo sin crearlo desde cero, ve a `File` > `Import` > `General` > `Existing Projects into Workspace` y busca la carpeta `PWM_Servo`.

## 1. Crear el Proyecto
Sigue los pasos 1 a 5 del [Blink](/PerifericosBasicos/HelloWorld/README.md#configuración-del-proyecto-en-stm32cubeide) y llama al proyecto `PWM_Servo`. En `Clock Configuration`, comprueba que **`APB1 Timer clocks`** marca **100 MHz**.

>[!Note]
>El Blink usa el cristal externo (HSE) como fuente del reloj, y el proyecto de esta carpeta, el oscilador interno (HSI). Los dos llegan a 100 MHz, así que los cálculos no cambian. El HSE es más preciso.

## 2. Configurar el PWM
En `Pinout & Configuration` > `Timers` > **`TIM2`**, ajusta la sección `Mode`:

  | Campo | Valor | Por qué |
  |---|---|---|
  | `Clock Source` | `Internal Clock` | 100 MHz |
  | `Channel1` | `PWM Generation CH1` | Servo 1 |
  | `Channel2` | `PWM Generation CH2` | Servo 2 |

  Después, en `Parameter Settings`:

  | Campo | Valor | Por qué |
  |---|---|---|
  | `Prescaler` | `200-1` | 100 MHz → 500 kHz (2 µs por cuenta) |
  | `Counter Mode` | `Up` | Cuenta de 0 a `ARR` |
  | `Counter Period` | `10000-1` | 500 kHz → 50 Hz |
  | `auto-reload preload` | `Disable` | La frecuencia no cambia durante el programa |

  Y en **cada canal** (`PWM Generation Channel 1` y `2`), deja los valores predeterminados:

  | Campo | Valor | Por qué |
  |---|---|---|
  | `Mode` | `PWM mode 1` | Más `CCR`, más ancho de pulso |
  | `Pulse` | `0` | Sin pulso hasta que el programa pida un ángulo |
  | `Output compare preload` | `Enable` | Sin pulsos defectuosos |
  | `Fast Mode` | `Disable` | No hace falta |
  | `CH Polarity` | `High` | El pulso es el nivel alto |

  Comprueba en el *pinout* que los pines asignados son `PA0` (`TIM2_CH1`) y `PA1` (`TIM2_CH2`).

## 3. Generar el Código
Haz clic en el icono de la llave amarilla para generar el código base.

  ![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

  STM32CubeIDE crea en `main.c` la función `MX_TIM2_Init()`. Esta es su parte principal, resumida y con comentarios añadidos:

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
  >Este código **configura** el PWM, pero no lo arranca. De eso se encarga `HAL_TIM_PWM_Start()`, que debes escribir tú.

## 4. Conexiones Físicas

  | Cable del servo | Color habitual | Conexión |
  |---|---|---|
  | Señal, servo 1 | Naranja o amarillo | `PA0` |
  | Señal, servo 2 | Naranja o amarillo | `PA1` |
  | Alimentación | Rojo | `5V` de la **fuente externa** |
  | GND | Marrón o negro | `GND` de la fuente **y** `GND` de la placa |

  >[!Caution]
  >- No alimentes los servos desde el pin de 3,3 V de la placa. Al arrancar consumen cientos de mA y pueden reiniciar o dañar la placa.
  >- Une los **GND** de la fuente y de la placa. Sin un GND común, el servo no reconoce la señal.
  >- Conecta a `PA0` y `PA1` solo el cable de señal, nunca los 5 V.

  La mayoría de los servos de 5 V aceptan una señal de 3,3 V. Si el tuyo no responde, añade un adaptador de niveles.

# Ejemplo: Control de Servomotores

## Código de `PWM_Servo`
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

## Explicación de `PWM_Servo`
- **`HAL_TIM_PWM_Start()`** activa la salida de un canal y arranca el contador. Hay que llamarla **una vez por canal**: si olvidas uno, ese servo no recibe señal.
- **`set_servo_angle()`** aplica la fórmula del [apartado c](#c-ángulo-del-servomotor). El resultado se mide en cuentas de 2 µs, no en microsegundos.
- **`__HAL_TIM_SET_COMPARE()`** escribe el `CCR` del canal. El pulso nuevo empieza en el siguiente periodo, como máximo 20 ms después.
- **La función no espera a que el servo llegue.** Solo cambia el pulso; el servo tarda unas décimas de segundo en moverse. De eso se encarga `HAL_Delay(1000)`.
- **Un ángulo mayor de 180 se limita.** Sin ese límite, un valor de 255 generaría un pulso de 3,3 ms, que empuja el servo contra su tope mecánico, donde se calienta y puede dañarse.

## Calibrar el servo
Los extremos de 0,5 y 2,5 ms son habituales, pero **no todos los servos los alcanzan**. Algunos llegan a su tope antes.

1. Empieza con un margen prudente, de 1 a 2 ms. En cuentas son 500 y 1000, así que la pendiente es (1000 − 500) / 180 = 2,78:
   ```C
   uint16_t pulse = (uint16_t)(2.78 * angle + 500);
   ```
2. Amplía cada extremo en pasos de 25 cuentas (50 µs), recalcula la pendiente y observa el servo en 0° y en 180°.
3. Si zumba, vibra o se calienta en un extremo, está forzando el tope. Retrocede un paso.

>[!Note]
>El oscilador interno (HSI) tiene una precisión típica de ±1 %, y el pulso se desvía en la misma proporción. En un pulso de 2,5 ms son 25 µs, unos 2°. Si lo necesitas más exacto, usa el HSE.

# Cargar el Programa en la Placa
Conecta el ST-Link V2 y sigue los pasos del [Blink](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa).

>[!Note]
>Los servos se mueven **en cuanto termina la grabación** o se reinicia la placa. Deja libre su recorrido antes de grabar.

>[!Tip]
>Con el programa detenido en el depurador, abre `Window` > `Show View` > `SFRs` y busca `TIM2`. `PSC` debe valer `199` y `ARR`, `9999`. `CCR1` y `CCR2` muestran el pulso de cada servo.

# ¿Por qué funciona así?

- **El pin lo controla el timer, no el GPIO.** `PA0` y `PA1` están en modo *Alternate Function* y conectados a `TIM2`. `HAL_GPIO_WritePin()` no tiene efecto sobre ellos.
- **No hay interrupciones.** El hardware sube y baja la señal al comparar el contador con `CCR`. `HAL_Delay()` detiene el programa, pero no la señal.
- **Los dos servos comparten timer.** Necesitan la misma frecuencia (50 Hz) y cada uno tiene su propio `CCR`.
- **Los servos no se mueven al arrancar el PWM.** `Pulse` vale 0, así que no hay pulsos hasta la primera llamada a `set_servo_angle()`.
- **La frecuencia se cambia con cuidado.** Si quieres variar `ARR` con el programa en marcha, activa antes `auto-reload preload`. Sin esa opción, si el contador ya pasó del nuevo `ARR`, sigue hasta el final de sus 32 bits: a 500 kHz son más de dos horas sin pulsos.

# Adaptar el Ejemplo a Otro STM32
Con otro reloj solo hay que recalcular el `Prescaler`. Si mantienes 10 000 cuentas y 50 Hz, cada cuenta sigue durando 2 µs y **el código no cambia**.

Por ejemplo, los timers del STM32F103 funcionan a 72 MHz:

$$PSC + 1 = \frac{72\,000\,000}{50 \times 10\,000} = 144$$

| | STM32F411 | STM32F103 |
|---|---|---|
| Reloj de `TIM2` | 100 MHz | 72 MHz |
| `Prescaler` | `200-1` | `144-1` |
| `Counter Period` | `10000-1` | `10000-1` |
| Duración de una cuenta | 2 µs | 2 µs |
| `CCR` de 0° a 180° | 250 a 1250 | 250 a 1250 |

Si cambias de timer o de canal, sustituye también `&htim2` y `TIM_CHANNEL_x` en el código.

# Resultado Esperado
La secuencia avanza un paso por segundo y se repite:

| Paso | Servo 1 (`PA0`) | Servo 2 (`PA1`) |
|---|---|---|
| 1 | 0° (0,5 ms) | 180° (2,5 ms) |
| 2 | 90° (1,5 ms) | 90° (1,5 ms) |
| 3 | 180° (2,5 ms) | 0° (0,5 ms) |

## Verificación con osciloscopio
La frecuencia se mantiene cerca de 50 Hz y solo cambia el ancho del pulso.

**Posición a 0° (`CCR` = 250)**

![Señal PWM para 0°](/PerifericosBasicos/PWM/Images/0Degrees.jpg)

**Posición a 180° (`CCR` = 1250)**

![Señal PWM para 180°](/PerifericosBasicos/PWM/Images/180Degrees.jpg)

| Medida | Teoría, 0° | Captura, 0° | Teoría, 180° | Captura, 180° |
|---|---|---|---|---|
| Frecuencia | 50 Hz | 50,1 Hz | 50 Hz | 50,2 Hz |
| Periodo | 20 ms | 19,9 ms | 20 ms | 19,9 ms |
| Ancho de pulso | 0,5 ms | 0,44 ms | 2,5 ms | 2,44 ms |
| Ciclo de trabajo | 2,5 % | 2 % | 12,5 % | 12 % |

El ancho se midió con los cursores (`T`, arriba a la izquierda), que se colocan a mano. Con 2 ms por división, unas centésimas de milisegundo de diferencia son normales. Para medirlo mejor, amplía el pulso con una escala de tiempo menor.

## Si algo falla

| Síntoma | Causa probable | Qué revisar |
|---|---|---|
| No hay señal en el pin | El canal no se arrancó, o el pin es otro | `HAL_TIM_PWM_Start()` y el *pinout* |
| Funciona un servo y el otro no | Falta arrancar su canal | Una llamada a `HAL_TIM_PWM_Start()` por canal |
| El servo no se mueve ni hace fuerza | Falta la alimentación o el GND común | Fuente de 5 V y GND |
| El servo no se mueve, pero la señal es correcta | No reconoce los 3,3 V | Adaptador de niveles |
| El servo vibra o se mueve a tirones | Alimentación insuficiente | Fuente de 5 V de 1 A o más |
| El servo zumba en un extremo | Fuerza su tope mecánico | [Calibrar el servo](#calibrar-el-servo) |
| La placa se reinicia al mover los servos | Cae la tensión por su consumo | Alimentación separada para los servos |
| El servo 1 pierde la señal al pulsar KEY | El botón conecta `PA0` a GND | No pulsarlo, o cambiar de pin |
| La frecuencia no es de 50 Hz | Reloj o `Prescaler` incorrectos | `APB1 Timer clocks` y [apartado a](#a-frecuencia) |
| El pulso está invertido | Modo o polaridad | `PWM mode 1` y `CH Polarity` en `High` |

# Estructura del Directorio

```
PWM/
├── README.md
├── Images/                  # Capturas del osciloscopio
└── PWM_Servo/               # Proyecto de STM32CubeIDE: dos servomotores a 50 Hz
    ├── Core/Src/main.c      # Código del ejemplo
    └── PWM_Servo.ioc        # Configuración del timer y de los pines
```

# Próximas Implementaciones
- **Brillo de un LED**: PWM a 1 kHz con un ciclo de trabajo que sube y baja de forma gradual.
- **Movimiento suave**: avanzar el servo grado a grado desde la interrupción de un timer, sin bloquear el `while (1)`.
- **Motor de corriente continua**: PWM a 20 kHz con un puente H.

Para mover el servo con un potenciómetro, sigue con el ejemplo [ServomotorPotentiometer](/PerifericosBasicos/ServomotorPotentiometer/README.md).

# Referencias
- [STM32F411: hoja de datos y manual de referencia (RM0383)](https://www.st.com/en/microcontrollers-microprocessors/stm32f411ce.html), capítulo *General-purpose timers (TIM2 to TIM5)*, sección *PWM mode*.
- [AN5067: precisión del oscilador interno de los STM32](https://www.st.com/resource/en/application_note/dm00425536-how-to-optimize-stm32-mcus-internal-rc-oscillator-accuracy-stmicroelectronics.pdf).

# Licencia
Este proyecto está bajo la licencia MIT. Consulta el archivo [LICENSE](/LICENSE.md) para más detalles.
