# Periféricos Básicos en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32-blue)](https://www.st.com/content/st_com/en.html)

Guías para aprender a usar los periféricos de un **STM32** desde cero. Un **periférico** es un bloque del microcontrolador que hace una tarea concreta: medir una tensión, contar el tiempo, enviar datos... Cada carpeta tiene una guía y uno o varios proyectos listos para importar en **STM32CubeIDE**.

---

## Índice

- [Periféricos Básicos en STM32](#periféricos-básicos-en-stm32)
  - [Índice](#índice)
  - [Por Dónde Empezar](#por-dónde-empezar)
  - [Qué Necesita](#qué-necesita)
  - [Importar un Proyecto](#importar-un-proyecto)
  - [Glosario](#glosario)
  - [Organización de las Carpetas](#organización-de-las-carpetas)
  - [Licencia](#licencia)

---

## Por Dónde Empezar

Si es su primera vez, siga este orden. Cada guía se apoya en las anteriores:

| Orden | Guía | Qué aprenderá | Placa |
| :---: | --- | --- | --- |
| 1 | [HelloWorld](./HelloWorld/README.md) | Crear un proyecto, encender un LED y cargar el programa | Black Pill |
| 2 | [ButtonToggleLed](./ButtonToggleLed/README.md) | Leer un botón y evitar los rebotes | Black Pill |
| 3 | [UART](./UART/README.md) | Enviar texto a la computadora. Al principio basta con el modo bloqueante | Black Pill |
| 4 | [EXTI](./EXTI/README.md) | Reaccionar a un botón con interrupciones | Black Pill |
| 5 | [TimerInterrupt](./TimerInterrupt/README.md) | Ejecutar código cada cierto tiempo con un timer | Black Pill |
| 6 | [PWM](./PWM/README.md) | Variar el brillo de un LED y mover servomotores | Black Pill |
| 7 | [ADC](./ADC/README.md) | Medir una tensión, por ejemplo la de un potenciómetro | Blue Pill |
| 8 | [I2C](./I2C/README.md) | Hablar con sensores y relojes usando dos cables | Black Pill |
| 9 | [SPI](./SPI/README.md) | Hablar con memorias y pantallas a alta velocidad | Black Pill |
| 10 | [USB-CDC](./USB-CDC/README.md) | Comunicarse con la computadora por el cable USB | Black Pill |

Estas guías combinan varios periféricos en un pequeño proyecto:

| Guía | Combina | Placa |
| --- | --- | --- |
| [MatrixKeypad](./MatrixKeypad/README.md) | GPIO y UART: teclado de 16 teclas | Blue Pill |
| [ServomotorPotentiometer](./ServomotorPotentiometer/README.md) | ADC y PWM: un servo que sigue a un potenciómetro | Blue Pill |
| [StepperWithTimer](./StepperWithTimer/README.md) | GPIO y timer: motor a pasos | Blue Pill |

---

## Qué Necesita

- **STM32CubeIDE 1.19** o una versión anterior: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html). Es gratuito. La versión 2.x ya no incluye la herramienta de configuración: consulte [qué hacer en ese caso](./HelloWorld/README.md#componentes-requeridos).
- **Una placa**: la **Black Pill** (STM32F411CEU6) sirve para la mayoría de las guías. Algunas usan la **Blue Pill** (STM32F103C8T6).
- **ST-Link V2**, para cargar los programas en la placa.
- **Convertidor TTL a USB**, para ver texto en la computadora (a partir de la guía de UART).
- Conocimientos básicos de **C**: variables, funciones, `if` y `while`.

Cada guía indica los componentes adicionales.

---

## Importar un Proyecto

Para probar un ejemplo sin crearlo desde cero:

1. [Descargue o clone el repositorio](/README.md#cómo-empezar) **completo**.
2. En STM32CubeIDE, vaya a `File` > `Import` > `General` > `Existing Projects into Workspace`.
3. En `Select root directory`, busque la carpeta de la guía, por ejemplo `PerifericosBasicos/HelloWorld`.
4. Marque el proyecto que quiera y pulse `Finish`. **No** marque `Copy projects into workspace`: algunos proyectos usan archivos de otras carpetas del repositorio.
5. Abra `Core/Src/main.c` y [cargue el programa en la placa](./HelloWorld/README.md#cargar-el-programa-en-la-placa).

---

## Glosario

Términos que aparecen en casi todas las guías.

**El microcontrolador**

| Término | Significado |
| --- | --- |
| **GPIO** | Pin que el programa controla (salida) o lee (entrada) |
| **Puerto** | Grupo de pines, identificado con una letra. `PB10` es el pin 10 del puerto B; en el código se escribe `GPIOB, GPIO_PIN_10` |
| **Pinout** | Dibujo o lista con la función de cada pin |
| **Nivel alto / bajo** | Tensión de un pin: 3.3 V (1) o 0 V (0) |
| **Pull-up / pull-down** | Resistencia que mantiene un pin en alto / en bajo cuando nada más lo controla |
| **Push-pull / open-drain** | Tipos de salida. *Push-pull* pone el pin en alto o en bajo; *open-drain* sólo lo lleva a bajo y necesita una pull-up para el nivel alto |
| **Al aire** | Pin sin conectar a nada. Su lectura cambia al azar |
| **Flanco** | Instante en que una señal cambia de nivel: de subida o de bajada |
| **Registro** | Casilla de memoria del hardware. Escribir en ella configura un periférico; leerla devuelve su estado |
| **HSE / HSI** | Reloj del cristal externo / reloj interno del chip. Ambos sirven; el HSE es más preciso |
| **PLL** | Circuito que multiplica la frecuencia del reloj |
| **APB1 / APB2** | Caminos internos (*buses*) que conectan los periféricos. Importan porque cada uno tiene su propia velocidad |
| **Timer** | Contador del hardware que mide el tiempo sin ocupar a la CPU |

**Las herramientas**

| Término | Significado |
| --- | --- |
| **HAL** | Biblioteca de STMicroelectronics con funciones para manejar el hardware |
| **STM32CubeMX** | Herramienta gráfica, incluida en STM32CubeIDE hasta la versión 1.19, que genera el código de configuración. Se abre con el archivo `.ioc` |
| **Handle** (manejador) | Variable que representa un periférico, como `huart1` o `htim2`. Se pasa a las funciones de la HAL con `&` delante |
| **Depurar** (*debug*) | Ejecutar el programa paso a paso desde la computadora para encontrar errores |
| **Driver** (controlador) | En la computadora, el programa que le permite usar un dispositivo. En un circuito, el chip que entrega la corriente que un pin no puede dar |
| **Terminal serie** | Programa de la computadora que muestra el texto recibido por un puerto serie, como PuTTY |
| **8N1** | Configuración habitual del puerto serie: 8 bits de datos, sin paridad y 1 bit de parada |

**El programa**

| Término | Significado |
| --- | --- |
| **Bucle principal** | El `while (1)` de `main.c`: se repite mientras la placa esté encendida |
| **Bloqueante** | Función que no regresa hasta terminar. Mientras tanto, el programa no hace nada más |
| **Polling** (sondeo) | Preguntar una y otra vez si algo ya ocurrió |
| **Interrupción** | Aviso del hardware que detiene un momento el programa para ejecutar una función |
| **ISR** (o *IRQ handler*) | La función que se ejecuta al llegar una interrupción. Debe ser breve |
| **NVIC** | Parte del microcontrolador que gestiona las interrupciones. Si una no está habilitada ahí, no llega |
| **Callback** | Función que usted escribe y que la HAL llama cuando ocurre algo |
| **DMA** | Circuito que copia datos entre un periférico y la memoria sin usar la CPU |
| **Buffer** | Arreglo donde se guardan datos temporalmente |
| **Timeout** | Tiempo máximo que se espera antes de abandonar una operación |
| **`volatile`** | Indica al compilador que una variable puede cambiar desde una interrupción |
| **Bandera** (*flag*) | Variable o bit que indica si algo ocurrió: 1 es sí y 0 es no |
| **`uint8_t`, `uint16_t`, `uint32_t`** | Enteros sin signo de 8, 16 y 32 bits |
| **`0x...`** | Número en hexadecimal: `0x10` es 16 |

**Expresiones de C que aparecen en los ejemplos**

| Expresión | Significado |
| --- | --- |
| **Prototipo** | Primera línea de una función, terminada en `;`. Se escribe antes de `main()` para poder usar la función aunque esté definida más abajo |
| **`&x`** | La dirección de `x` en la memoria. Se usa para que una función trabaje con la variable original |
| **`*p`** | En un parámetro, como `uint8_t *p`, indica que se recibe una dirección (un **puntero**) |
| **`p->campo`** | El dato `campo` de la estructura a la que apunta `p`. `htim->Instance` es el timer que representa `htim` |
| **`(uint8_t *)x`** | **Casteo**: indica al compilador que trate `x` como otro tipo |
| **`a ? b : c`** | Vale `b` si `a` es verdadero y `c` si no |
| **`static`** | En una variable dentro de una función: conserva su valor entre llamadas. Fuera: sólo se usa en ese archivo |
| **`extern`** | La variable está definida en otro archivo |
| **`sizeof(x)`** | Cuántos bytes ocupa `x` |
| **`strlen(s)`** | Cuántos caracteres tiene un texto |
| **`snprintf(...)`** | Como `printf`, pero escribe el texto en un arreglo. `%d` se sustituye por un número y `%s`, por un texto |
| **`memcpy`, `memcmp`, `memset`** | Copiar, comparar y rellenar bytes |

---

## Organización de las Carpetas

Todas las carpetas siguen la misma estructura:

```
Periferico/
├── README.md            # Guía
├── images/              # Imágenes de la guía, si las tiene
└── Proyecto/            # Uno o varios proyectos de STM32CubeIDE
    ├── Proyecto.ioc     # Configuración de los pines y periféricos
    └── Core/Src/main.c  # Código del ejemplo
```

Y todas las guías siguen el mismo orden: **conceptos**, **componentes**, **preparación del proyecto**, **ejemplos** y **solución de problemas**.

En cada proyecto, `Core/` contiene el código que se edita. `Drivers/` contiene la HAL y no hace falta modificarla.

>[!Note]
> Los proyectos de la Black Pill funcionan a 100 MHz y los de la Blue Pill, a 72 MHz, salvo que la guía indique otra cosa. Algunos usan el HSE y otros el HSI: la velocidad es la misma.

---

## Licencia

Este proyecto se distribuye bajo la licencia MIT. Consulte el archivo [LICENSE](/LICENSE.md) para más detalles.
