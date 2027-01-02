# Motor a Pasos con Timer en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F103-blue)](https://www.st.com/en/microcontrollers-microprocessors/stm32f1-series.html)
[![TIM](https://img.shields.io/badge/Peripheral-TIM-orange)](https://es.wikipedia.org/wiki/Temporizador)

Guía para girar un **motor a pasos 28BYJ-48** un ángulo exacto con un **STM32**. Usa cuatro salidas digitales para mover el motor y un **timer** para controlar su velocidad.

---

## Índice

- [Motor a Pasos con Timer en STM32](#motor-a-pasos-con-timer-en-stm32)
  - [Índice](#índice)
  - [Descripción General](#descripción-general)
  - [Conceptos Básicos](#conceptos-básicos)
    - [¿Qué es un Motor a Pasos?](#qué-es-un-motor-a-pasos)
    - [¿Por Qué Hace Falta un Driver?](#por-qué-hace-falta-un-driver)
    - [Paso Completo (*Full-Step*)](#paso-completo-full-step)
    - [Medio Paso (*Half-Step*)](#medio-paso-half-step)
    - [De RPM a Microsegundos](#de-rpm-a-microsegundos)
  - [Componentes Requeridos](#componentes-requeridos)
  - [Preparación del Proyecto](#preparación-del-proyecto)
    - [1. Crear un Nuevo Proyecto](#1-crear-un-nuevo-proyecto)
    - [2. Configuración de los Pines](#2-configuración-de-los-pines)
    - [3. Configuración del TIM1](#3-configuración-del-tim1)
    - [4. Generar el Código](#4-generar-el-código)
    - [5. Conexiones Físicas](#5-conexiones-físicas)
  - [Ejemplo: Girar un Ángulo](#ejemplo-girar-un-ángulo)
    - [Definiciones y Arranque](#definiciones-y-arranque)
    - [Esperar Microsegundos](#esperar-microsegundos)
    - [Controlar la Velocidad](#controlar-la-velocidad)
    - [Activar las Bobinas](#activar-las-bobinas)
    - [Girar un Ángulo Exacto](#girar-un-ángulo-exacto)
    - [Usar Paso Completo](#usar-paso-completo)
  - [Resultado](#resultado)
  - [Para Practicar](#para-practicar)
  - [Solución de Problemas](#solución-de-problemas)
  - [Consideraciones Importantes](#consideraciones-importantes)
  - [Estructura del Directorio](#estructura-del-directorio)
  - [Referencias](#referencias)
  - [Licencia](#licencia)

---

## Descripción General

Un motor normal gira sin parar mientras recibe corriente. Un motor **a pasos** avanza un poco con cada orden, así que el programa sabe cuánto ha girado sin necesidad de un sensor. Por eso se usa en impresoras 3D, persianas y brazos robóticos.

**Antes de empezar** conviene haber completado:

- [Blink](/PerifericosBasicos/HelloWorld/README.md): crear un proyecto y manejar salidas digitales.
- [TimerInterrupt](/PerifericosBasicos/TimerInterrupt/README.md): qué son el `Prescaler` y el `Counter Period` de un timer. Aquí se usan, pero sin interrupciones.

---

## Conceptos Básicos

### ¿Qué es un Motor a Pasos?

Por dentro tiene varios electroimanes, llamados **bobinas** o **fases**, alrededor de un eje con imanes. Al activar una bobina, el eje se alinea con ella. Si se activan en orden, el eje las va siguiendo y gira:

```
Bobina A  ->  Bobina B  ->  Bobina C  ->  Bobina D  ->  (vuelve a A)
```

- Activarlas en el orden **contrario** invierte el giro.
- Cambiarlas más **rápido** aumenta la velocidad, hasta un límite: si es demasiado rápido, el eje no alcanza a seguirlas y el motor sólo vibra.

El **28BYJ-48** tiene además una reductora de engranajes. Gira despacio, pero con más fuerza y precisión.

### ¿Por Qué Hace Falta un Driver?

Una bobina consume unos 100 mA o más, mucho más de lo que puede entregar un pin del STM32 (20 mA como mucho). El **ULN2003** actúa como un conjunto de interruptores: el STM32 le indica qué bobina activar y él deja pasar la corriente de la fuente.

### Paso Completo (*Full-Step*)

Se activan **dos bobinas a la vez**. Da más fuerza (*torque*). Son 4 combinaciones que se repiten:

| Paso | A | B | C | D |
| :---: | :---: | :---: | :---: | :---: |
| 0 | 1 | 1 | 0 | 0 |
| 1 | 0 | 1 | 1 | 0 |
| 2 | 0 | 0 | 1 | 1 |
| 3 | 1 | 0 | 0 | 1 |

Una vuelta completa necesita **2048 pasos**, es decir, 512 repeticiones de la tabla.

### Medio Paso (*Half-Step*)

Se alternan **una y dos bobinas**. El movimiento es más suave y el doble de preciso, con algo menos de fuerza. Son 8 combinaciones:

| Paso | A | B | C | D |
| :---: | :---: | :---: | :---: | :---: |
| 0 | 1 | 0 | 0 | 0 |
| 1 | 1 | 1 | 0 | 0 |
| 2 | 0 | 1 | 0 | 0 |
| 3 | 0 | 1 | 1 | 0 |
| 4 | 0 | 0 | 1 | 0 |
| 5 | 0 | 0 | 1 | 1 |
| 6 | 0 | 0 | 0 | 1 |
| 7 | 1 | 0 | 0 | 1 |

Una vuelta completa necesita **4096 medios pasos**: cada uno gira 360° / 4096 ≈ 0.088°. **Es el modo que usa el ejemplo.**

### De RPM a Microsegundos

La velocidad se mide en **RPM** (vueltas por minuto). Para conseguirla hay que calcular cuánto esperar entre un medio paso y el siguiente. Un minuto tiene 60 000 000 µs:

$$espera = \frac{60\,000\,000}{4096 \times RPM}$$

A 13 RPM: 60 000 000 / (4096 × 13) ≈ **1126 µs**.

`HAL_Delay` sólo cuenta milisegundos enteros, así que no sirve para esperar 1.126 ms. Por eso se usa un timer.

---

## Componentes Requeridos

- **STM32CubeIDE 1.19**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html)
- **Placa de desarrollo**: STM32F103C8T6 (Blue Pill) o compatible.
- **Programador/depurador**: ST-Link V2.
- **Motor a pasos 28BYJ-48** de 5 V.
- **Módulo driver ULN2003**.
- **Fuente de 5 V** (500 mA o más) para el motor.
- Cables.

---

## Preparación del Proyecto

>[!Tip]
> Para probar el ejemplo sin crearlo, [importe el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto) y pase a las conexiones físicas. La placa es una Blue Pill: compruebe antes la posición de [sus puentes](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103).

### 1. Crear un Nuevo Proyecto
Siga los pasos del tutorial [Blink](/PerifericosBasicos/HelloWorld/README.md#preparación-del-proyecto) con [los cambios para la Blue Pill](/PerifericosBasicos/HelloWorld/README.md#si-usa-una-blue-pill-stm32f103): microcontrolador `STM32F103C8T6`, HSE de 8 MHz y reloj a 72 MHz. En esta guía se llama `StepperMotorWithTimer`.

### 2. Configuración de los Pines
Configure `PA1`, `PA2`, `PA3` y `PA4` como `GPIO_Output`.

### 3. Configuración del TIM1
En `Timers` > `TIM1`, seleccione `Internal Clock` como `Clock Source`. Después, en `Parameter Settings`:

| Parámetro | Valor | Efecto |
| --- | --- | --- |
| `Prescaler` | `72-1` | 72 MHz / 72 = 1 MHz: el contador avanza **1 cada µs** |
| `Counter Mode` | Up | Cuenta hacia arriba |
| `Counter Period` | `0xFFFF` (65535) | El máximo de un contador de 16 bits |

Así, el valor del contador es directamente el número de microsegundos transcurridos.

### 4. Generar el Código
Haga clic en el icono del engranaje amarillo para generar el código base.
![Generar_Codigo](/PerifericosBasicos/HelloWorld/images/CodeGeneration.png)

### 5. Conexiones Físicas

Realice las conexiones con la placa **desconectada** de la alimentación.

| Desde | Hasta (módulo ULN2003) | Bobina |
| --- | --- | :---: |
| `PA1` | `IN1` | A |
| `PA2` | `IN2` | B |
| `PA3` | `IN3` | C |
| `PA4` | `IN4` | D |
| `5V` de la fuente | `+` | |
| `GND` de la fuente **y** `GND` de la placa | `-` | |

El motor se enchufa en el conector blanco del módulo. Sólo entra en una posición.

>[!Warning]
> - No alimente el motor desde el pin de 3.3 V de la placa.
> - Una los **GND** de la fuente y de la placa. Sin un GND común, el driver no reconoce las señales.

---

## Ejemplo: Girar un Ángulo

A continuación se explican las partes principales. El código completo está en [`main.c`](/PerifericosBasicos/StepperWithTimer/StepperMotorWithTimer/Core/Src/main.c).

Son varias funciones largas, así que lo más sencillo es [importar el proyecto](/PerifericosBasicos/README.md#importar-un-proyecto). Si parte de uno nuevo, copie de ese archivo el contenido de estas secciones en las mismas secciones del suyo:

| Sección | Contenido |
| --- | --- |
| `USER CODE BEGIN PD` | Las constantes |
| `USER CODE BEGIN PFP` | Los prototipos de las funciones |
| `USER CODE BEGIN 2` | El arranque del timer |
| `USER CODE BEGIN WHILE` | La secuencia de movimientos |
| `USER CODE BEGIN 4` | Todas las funciones |

### Definiciones y Arranque

```C
/* USER CODE BEGIN PD */
#define STEPS_PER_REV 4096      // Medios pasos por vuelta
#define CLOCKWISE 0             // Sentido horario
#define COUNTER_CLOCKWISE 1     // Sentido antihorario
/* USER CODE END PD */
```

```C
  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim1);   // Sin esta línea el contador no avanza
  reset_stepper_pins();         // Todas las bobinas apagadas
  /* USER CODE END 2 */
```

### Esperar Microsegundos

Pone el contador a 0 y espera a que llegue al valor pedido:

```C
void delay(uint16_t us)
{
  __HAL_TIM_SET_COUNTER(&htim1, 0);
  while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}
```

El máximo es 65 535 µs (unos 65 ms), porque el contador es de 16 bits.

>[!Important]
> Si olvida `HAL_TIM_Base_Start(&htim1)`, el contador se queda en 0 y el programa no sale nunca de `delay()`.

### Controlar la Velocidad

Aplica la fórmula de [RPM a microsegundos](#de-rpm-a-microsegundos):

```C
void stepper_set_rpm(int rpm)
{
  if (rpm < 1) rpm = 1;   // Evita dividir entre cero
  delay(60000000/STEPS_PER_REV/rpm);
}
```

A pesar de su nombre, no guarda la velocidad: **hace la espera**. Hay que llamarla después de cada medio paso.

### Activar las Bobinas

`stepper_half_drive(step)` recibe un número de 0 a 7 y activa las bobinas de esa fila de la [tabla de medio paso](#medio-paso-half-step). Por ejemplo, la fila 1:

```C
    case 1:
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);     // IN1 (A) = 1
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);     // IN2 (B) = 1
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);   // IN3 (C) = 0
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);   // IN4 (D) = 0
      break;
```

`reset_stepper_pins()` apaga las cuatro. Úsela al terminar un movimiento: el motor deja de consumir y no se calienta, aunque pierde la fuerza que lo mantenía en su sitio.

### Girar un Ángulo Exacto

Esta función reúne todo lo anterior. Es la que conviene usar en sus programas:

```C
void stepper_step_angle(float angle, int direction, int rpm)
{
  static int phase = 0;   // Fila actual de la tabla; se recuerda entre llamadas
  int steps = (int)(angle * STEPS_PER_REV / 360.0f + 0.5f);   // Grados -> medios pasos

  for (int i = 0; i < steps; i++)
  {
    phase = (phase + (direction == CLOCKWISE ? 7 : 1)) % 8;   // Fila anterior o siguiente
    stepper_half_drive(phase);
    stepper_set_rpm(rpm);
  }
}
```

- **Cálculo de los pasos**: 90° son 90 × 4096 / 360 = 1024 medios pasos. El `+ 0.5f` redondea al más cercano.
- **`% 8`** (resto de dividir entre 8) hace que, tras la fila 7, se vuelva a la 0.
- **`+ 7`** equivale a retroceder una fila: (3 + 7) % 8 = 2. Así se invierte el giro sin usar números negativos.
- **`static`** conserva `phase` entre llamadas, para continuar desde la última posición.

Las dos primeras pruebas del programa no la usan: recorren la tabla con dos `for`, de 7 a 0 y de 0 a 7, para mostrar cómo se hace a mano.

Ejemplos de uso:

```C
stepper_step_angle(90, CLOCKWISE, 10);            // 90° en sentido horario a 10 RPM
stepper_step_angle(180, COUNTER_CLOCKWISE, 5);    // 180° en sentido antihorario a 5 RPM
```

### Usar Paso Completo

El proyecto incluye también `stepper_full_drive(step)`, de 0 a 3, aunque el programa principal no la usa. Como `stepper_set_rpm` está calculada para medio paso, llámela **dos veces** por cada paso completo; de lo contrario, el motor intentará girar al doble de velocidad. Para probarlo, ponga este código dentro del `while (1)` en lugar del que hay:

```C
for (int i = 0; i < 512; i++)       // 512 x 4 = 2048 pasos: una vuelta
{
  for (int step = 0; step < 4; step++)
  {
    stepper_full_drive(step);
    stepper_set_rpm(10);
    stepper_set_rpm(10);
  }
}
reset_stepper_pins();
```

---

## Resultado

[Cargue el programa en la placa](/PerifericosBasicos/HelloWorld/README.md#cargar-el-programa-en-la-placa) y alimente el motor. El programa repite esta secuencia a 13 RPM:

1. Media vuelta en sentido horario.
2. Media vuelta en sentido antihorario.
3. Una vuelta horaria en 4 tramos de 90°, con una pausa de 1 s entre ellos.
4. Una vuelta antihoraria, también en 4 tramos.

Entre un movimiento y otro hay una pausa de 1 s, y de 3 s al terminar la secuencia. Si gira al revés, consulte la [solución de problemas](#solución-de-problemas).

Los LEDs del módulo ULN2003 muestran qué bobinas están activas. A esta velocidad parecen todos encendidos.

---

## Para Practicar

1. Pegue un trozo de cinta al eje para ver mejor el giro.
2. Baje la velocidad a 1 RPM y observe la secuencia en los LEDs del módulo.
3. Suba las RPM poco a poco hasta que el motor deje de girar y sólo vibre. Ese es su límite.
4. Haga que el motor avance como un segundero: 6° cada segundo.

---

## Solución de Problemas

| Síntoma | Causa probable | Qué revisar |
| --- | --- | --- |
| El motor vibra, pero no gira | Demasiado rápido, o cables en otro orden | Bajar a 5 RPM; `PA1` a `PA4` con `IN1` a `IN4` |
| No se mueve y los LEDs del módulo están apagados | Falta la alimentación o el GND común | Fuente de 5 V y GND unidos |
| No se mueve y los LEDs no cambian | El programa está detenido en `delay()` | `HAL_TIM_Base_Start(&htim1)` antes del `while (1)` |
| Gira al revés | Orden de las bobinas invertido | Invertir los cuatro cables: `PA1` a `IN4`, `PA2` a `IN3`, `PA3` a `IN2` y `PA4` a `IN1` |
| Gira mucho más despacio de lo esperado | Reloj distinto de 72 MHz | `Clock Configuration` y `Prescaler` |
| Pierde pasos con carga | Falta fuerza | Bajar la velocidad o usar paso completo |

---

## Consideraciones Importantes

- **El programa se detiene mientras el motor gira.** Media vuelta a 13 RPM dura unos 2.3 s, durante los que no se atiende nada más. Para evitarlo, dé cada paso desde la [interrupción de un timer](/PerifericosBasicos/TimerInterrupt/README.md).
- **El motor no sabe dónde está al encender.** Sólo cuenta pasos desde el arranque. Si necesita una posición absoluta, añada un **fin de carrera**: un interruptor que el mecanismo pulsa al llegar a un punto conocido.
- **Los 4096 medios pasos por vuelta son aproximados.** La reducción real de muchos 28BYJ-48 no es exactamente 64:1, sino unos 63.7:1, y el error es de unos 2° por vuelta. Si lo nota, ajuste `STEPS_PER_REV` midiendo varias vueltas.
- **A 5 V, este motor gira como mucho a unas 15 RPM.**

---

## Estructura del Directorio

```
StepperWithTimer/
├── README.md
└── StepperMotorWithTimer/    # Giro por ángulos en modo medio paso
```

La carpeta `StepperMotorWithTimer` es un proyecto creado con **STM32CubeIDE**, listo para su [importación](/PerifericosBasicos/README.md#importar-un-proyecto).

---

## Referencias

Código y explicación adaptados de [ControllersTech](https://controllerstech.com/interface-stepper-motor-with-stm32/).

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
