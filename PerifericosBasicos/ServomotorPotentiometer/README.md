# Servomotor Controlado con un Potenciómetro en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F103-blue)](https://www.st.com/en/microcontrollers-microprocessors/stm32f1-series.html)
[![ADC + PWM](https://img.shields.io/badge/Peripheral-ADC%20%2B%20PWM-orange)](/PerifericosBasicos/README.md)

Guía para mover un **servomotor** girando un **potenciómetro** con un **STM32**. Une dos periféricos ya vistos: el [ADC](/PerifericosBasicos/ADC/README.md) lee la posición del potenciómetro y el [PWM](/PerifericosBasicos/PWM/README.md) mueve el servo.

---

## Índice

- [Servomotor Controlado con un Potenciómetro en STM32](#servomotor-controlado-con-un-potenciómetro-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Cómo se Controla un Servo?](#cómo-se-controla-un-servo)
    - [Convertir un Rango en Otro](#convertir-un-rango-en-otro)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración del ADC1](#2-configuración-del-adc1)
    - [3. Configuración del TIM1](#3-configuración-del-tim1)
    - [4. Generar el Código](#4-generar-el-código)
    - [5. Conexiones Físicas](#5-conexiones-físicas)
  - [Ejemplo: el Servo Sigue al Potenciómetro](#ejemplo-el-servo-sigue-al-potenciómetro)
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

El programa repite estos pasos 20 veces por segundo:

```
Potenciómetro  ──>   ADC    ──>    map()     ──>  set_servo_angle()  ──>  Servo
  0 a 3.3 V        0 a 4095      0° a 180°         pulso de 0.5 a 2.5 ms
```

**Antes de empezar** conviene haber completado:

- [ADC](/PerifericosBasicos/ADC/README.md), al menos el ejemplo 1 (polling).
- [PWM](/PerifericosBasicos/PWM/README.md), al menos el ejemplo de servomotores.

---

## Conceptos Básicos

### ¿Cómo se Controla un Servo?

Un servomotor recibe un **pulso** cada 20 ms (50 veces por segundo). La **duración** del pulso le indica a qué ángulo debe ir:

| Ángulo | Duración del pulso |
| ---: | ---: |
| 0° | 0.5 ms |
| 90° | 1.5 ms |
| 180° | 2.5 ms |

Un timer genera esos pulsos por hardware. El programa sólo cambia su duración.

### Convertir un Rango en Otro

El ADC entrega un número de 0 a 4095 y el servo necesita un ángulo de 0 a 180. Convertir un rango en otro es una regla de tres:

$$\acute{a}ngulo = \frac{valor \times 180}{4095}$$

Por ejemplo, con el potenciómetro a la mitad: 2048 × 180 / 4095 = 90°.

La función `map()` del ejemplo hace lo mismo con dos rangos cualesquiera, aunque no empiecen en 0:

$$y = \frac{(x - x_{min}) \times (y_{max} - y_{min})}{x_{max} - x_{min}} + y_{min}$$

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F103C8T6 (Blue Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **1 servomotor** de 50 Hz (SG90, MG90S...).
- **1 potenciómetro** de 1 a 10 kΩ.
- **Fuente de 5 V** (1 A o más) para el servo. Por ejemplo, un módulo de alimentación para protoboard o un cargador USB de 5 V con un adaptador de bornes.
- Protoboard y cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas. La placa es una Blue Pill: compruebe antes la posición de [sus puentes](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103).

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) con [los cambios para la Blue Pill](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103): microcontrolador `STM32F103C8T6`, HSE de 8 MHz y reloj a 72 MHz. En esta guía se llama `ServomotorPotentiometer`.

### 2. Configuración del ADC1
Habilite `IN0` (`PA0`) en `Analog` > `ADC1` y ajuste el reloj del ADC a **12 MHz**, tal como se describe en la [guía de ADC](/PerifericosBasicos/ADC/README.md#2-configuración-del-adc1). Conserve los demás valores predeterminados.

>[!Note]
> El proyecto del repositorio tiene `Continuous Conversion Mode` en `Enabled`. Aquí no cambia el resultado, porque el programa inicia y detiene el ADC en cada lectura.

### 3. Configuración del TIM1
En `Timers` > `TIM1`:

- `Clock Source`: `Internal Clock`
- `Channel1`: `PWM Generation CH1`

Se configurará automáticamente el pin `PA8`. Después, en `Parameter Settings`:

| Parámetro | Valor | Efecto |
| --- | --- | --- |
| `Prescaler` | `144-1` | 72 MHz / 144 = 500 kHz: cada cuenta del timer dura **2 µs** |
| `Counter Period` | `10000-1` | 10 000 cuentas × 2 µs = **20 ms** |
| `Mode` (canal 1) | PWM mode 1 | |
| `Pulse` (canal 1) | `0` | El programa lo cambiará |

El origen de estos valores se explica en la [guía de PWM](/PerifericosBasicos/PWM/README.md#cálculo-de-los-parámetros).

>[!Note]
> El proyecto del repositorio usa `144` y `10000`, sin restar 1. La frecuencia resulta de 49.7 Hz en lugar de 50 Hz, una diferencia que el servo no nota.

### 4. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 5. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| Potenciómetro | STM32F103 |
| --- | --- |
| Un extremo | `3.3V` |
| Pata **central** | `PA0` |
| Otro extremo | `GND` |

| Cable del servo | Color habitual | Conexión |
| --- | --- | --- |
| Señal | Naranja o amarillo | `PA8` |
| Alimentación | Rojo | `5V` de la **fuente externa** |
| GND | Marrón o negro | `GND` de la fuente **y** `GND` de la placa |

>[!Warning]
> - Conecte el potenciómetro a **3.3 V**, no a 5 V: el ADC no los admite.
> - No alimente el servo desde el pin de 3.3 V de la placa. Al arrancar consume cientos de mA.
> - Una los **GND** de la fuente y de la placa. Sin un GND común, el servo no reconoce la señal.

---

## Ejemplo: el Servo Sigue al Potenciómetro

### Código del Ejemplo

Estas son las partes escritas a mano. Los comentarios `USER CODE` ya existen en `main.c`: pegue cada parte **entre** ellos, sin repetirlos ([dónde colocar el código](/PerifericosBasicos/HelloWorld/README.md#dónde-colocar-el-código)). Si un bloque incluye el `while (1)` entero, sustituya con él el que ya existe, desde `USER CODE BEGIN WHILE` hasta `USER CODE END 3`. El código completo está en [`main.c`](/PerifericosBasicos/ServomotorPotentiometer/ServomotorPotentiometer/Core/Src/main.c).

**Variables y prototipos**, antes de `main()`:

```C
/* USER CODE BEGIN PV */
uint16_t readValue;   // Valor leído del ADC (0-4095)
uint16_t PWM;         // Ángulo calculado (0-180)
/* USER CODE END PV */

/* USER CODE BEGIN PFP */
void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle);
uint16_t map(uint16_t x, uint16_t in_min, uint16_t in_max, uint16_t out_min, uint16_t out_max);
/* USER CODE END PFP */
```

**Arranque y bucle principal**, dentro de `main()`:

```C
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);   // Desde aquí el timer genera los pulsos
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */
  while (1)
  {
    HAL_ADC_Start(&hadc1);

    if (HAL_ADC_PollForConversion(&hadc1, 1000) == HAL_OK)
    {
      readValue = HAL_ADC_GetValue(&hadc1);             // 1. Leer el potenciómetro
      PWM = map(readValue, 0, 4095, 0, 180);            // 2. Convertirlo en un ángulo
      set_servo_angle(&htim1, TIM_CHANNEL_1, PWM);      // 3. Mover el servo
    }

    HAL_ADC_Stop(&hadc1);

    HAL_Delay(50);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

**Funciones**, después de `main()`:

```C
/* USER CODE BEGIN 4 */
void set_servo_angle(TIM_HandleTypeDef *htim, uint32_t channel, uint8_t angle)
{
  // Un pulso fuera de rango fuerza el servo contra su tope
  if (angle > 180) angle = 180;

  // Duración del pulso, en cuentas de 2 µs: 250 (0.5 ms) para 0° y 1250 (2.5 ms) para 180°
  uint16_t pulse = (uint16_t)(5.56 * angle + 250);

  __HAL_TIM_SET_COMPARE(htim, channel, pulse);
}

uint16_t map(uint16_t x, uint16_t in_min, uint16_t in_max, uint16_t out_min, uint16_t out_max)
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}
/* USER CODE END 4 */
```

### Explicación del Código

Siga un valor de principio a fin, con el potenciómetro a la mitad:

| Paso | Operación | Resultado |
| --- | --- | --- |
| 1. `HAL_ADC_GetValue` | 1.65 V | `readValue` = 2048 |
| 2. `map` | 2048 × 180 / 4095 | `PWM` = 90 (grados) |
| 3. `set_servo_angle` | 5.56 × 90 + 250 | `pulse` = 750 cuentas |
| 4. Timer | 750 × 2 µs | Pulso de 1.5 ms: el servo va a 90° |

- **La variable `PWM` guarda el ángulo**, no el pulso, a pesar de su nombre.
- **¿De dónde sale 5.56?** De 0° a 180° el pulso pasa de 250 a 1250 cuentas: (1250 − 250) / 180 ≈ 5.56 cuentas por grado. `(uint16_t)` descarta los decimales del resultado, porque el timer sólo admite enteros.
- **`__HAL_TIM_SET_COMPARE`** cambia la duración del pulso. El timer aplica el valor en el siguiente periodo, sin interrumpir el pulso en curso.
- **`map` multiplica antes de dividir.** Con enteros se pierden los decimales: 2048 / 4095 da 0, y el ángulo sería 0 en casi todo el recorrido.

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa) y alimente el servo. Al girar el potenciómetro, el servo lo sigue: en un extremo va a 0°, en el otro a 180° y a la mitad queda en 90°.

>[!Note]
> El servo puede moverse de golpe al arrancar, porque va directamente a la posición que marque el potenciómetro.

---

## Para Practicar

1. Invierta el sentido del giro intercambiando los dos últimos argumentos: `map(readValue, 0, 4095, 180, 0)`.
2. Limite el movimiento de 45° a 135° cambiando los dos últimos argumentos de `map`.
3. Muestre el ángulo en la terminal serie con el [USART1](/PerifericosBasicos/UART/README.md).
4. Promedie 8 lecturas antes de llamar a `map` y compruebe si el servo tiembla menos.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| El servo no se mueve ni hace fuerza | Falta la alimentación o el GND común | Fuente de 5 V y GND unidos |
| El servo tiembla en una posición fija | Ruido en la lectura, o fuente insuficiente | `Sampling Time` del [ADC](/PerifericosBasicos/ADC/README.md#2-configuración-del-adc1) a 55.5 ciclos y código generado de nuevo, fuente de 1 A o más, promediar lecturas |
| El servo se mueve solo, sin girar el potenciómetro | `PA0` está al aire | Pata **central** del potenciómetro en `PA0` |
| Zumba en un extremo | El servo no alcanza ese ángulo y fuerza su tope | [Calibrar el servo](/PerifericosBasicos/PWM/README.md#calibrar-el-servo): los números que se ajustan son `5.56` y `250` |
| La placa se reinicia al moverse el servo | Cae la tensión por su consumo | Alimentación separada para el servo |

---

## Consideraciones Importantes

- **No fuerce los extremos.** Muchos servos no llegan a los 180° completos. Si zumba o se calienta, reduzca el rango.
- **`set_servo_angle` limita el ángulo a 180°.** Con `map` nunca se supera, pero la comprobación protege el servo si llama a la función con otros valores.

---

## Estructura del Directorio

```
ServomotorPotentiometer/
├── README.md
└── ServomotorPotentiometer/    # Potenciómetro en PA0 y servo en PA8
```

La carpeta interior es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
