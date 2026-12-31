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

- **STM32CubeIDE**: [Descargar desde STMicroelectronics](https://www.st.com/en/development-tools/stm32cubeide.html). Es gratuito.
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
| **Nivel alto / bajo** | Tensión de un pin: 3.3 V (1) o 0 V (0) |
| **Pull-up / pull-down** | Resistencia que mantiene un pin en alto / en bajo cuando nada más lo controla |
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
| **STM32CubeMX** | Herramienta gráfica, incluida en STM32CubeIDE, que genera el código de configuración. Se abre con el archivo `.ioc` |
| **Handle** (manejador) | Variable que representa un periférico, como `huart1` o `htim2`. Se pasa a las funciones de la HAL con `&` delante |
| **Terminal serie** | Programa de la computadora que muestra el texto recibido por un puerto serie, como PuTTY |
| **8N1** | Configuración habitual del puerto serie: 8 bits de datos, sin paridad y 1 bit de parada |

**El programa**

| Término | Significado |
| --- | --- |
| **Bucle principal** | El `while (1)` de `main.c`: se repite mientras la placa esté encendida |
| **Bloqueante** | Función que no regresa hasta terminar. Mientras tanto, el programa no hace nada más |
| **Polling** (sondeo) | Preguntar una y otra vez si algo ya ocurrió |
| **Interrupción** | Aviso del hardware que detiene un momento el programa para ejecutar una función |
| **ISR** | La función que se ejecuta al llegar una interrupción. Debe ser breve |
| **NVIC** | Parte del microcontrolador que gestiona las interrupciones. Si una no está habilitada ahí, no llega |
| **Callback** | Función que usted escribe y que la HAL llama cuando ocurre algo |
| **DMA** | Circuito que copia datos entre un periférico y la memoria sin usar la CPU |
| **Buffer** | Arreglo donde se guardan datos temporalmente |
| **Timeout** | Tiempo máximo que se espera antes de abandonar una operación |
| **`volatile`** | Indica al compilador que una variable puede cambiar desde una interrupción |
| **`uint8_t`, `uint16_t`, `uint32_t`** | Enteros sin signo de 8, 16 y 32 bits |
| **`0x...`** | Número en hexadecimal: `0x10` es 16 |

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
