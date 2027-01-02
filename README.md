# STM32 Embedded Libraries and Examples
[![STM32](https://img.shields.io/badge/Platform-STM32-blue)](https://www.st.com/content/st_com/en.html)

¡Bienvenido al repositorio de **STM32 Embedded Libraries and Examples**! Aquí encontrarás una colección de librerías y ejemplos prácticos para facilitar el desarrollo de aplicaciones embebidas basadas en microcontroladores STM32.

## **Descripción General**

Este repositorio está dividido en cuatro secciones principales:

- **Librerias/**: Contiene librerías personalizadas para diferentes periféricos y módulos externos, como sensores, RTC, pantallas, módulos de radiofrecuencia y más.
- **ExamplesLibraries/**: Incluye ejemplos prácticos sencillos que demuestran cómo utilizar cada una de las librerías.
- **Projects/**: Incluye proyectos realizados con diversos microcontroladores STM32 con aplicaciones en sistemas embebidos.
- **PerifericosBasicos/**: Incluye ejemplos y explicaciones de cómo usar periféricos como Timers, Interrupciones, ADCs, etc. Si empieza con STM32, comience por su [índice y orden de aprendizaje](./PerifericosBasicos/README.md).

---

## **Librerías Disponibles**

| Librería | Versión | Descripción |
|----------|---------|-------------|
| [AHT10](./Librerias/AHT10/) | v1.0.0 | Sensor de temperatura y humedad (I2C) |
| [ANSII_Codes](./Librerias/ANSII_Codes/) | v1.0.0 | Códigos de escape ANSI para formato de salida por terminal/UART |
| [BME688](./Librerias/BME688/) | v1.0.0 | Sensor ambiental de gas, presión, temperatura y humedad (I2C) |
| [BMP280](./Librerias/BMP280/) | v1.0.0 | Sensor de presión barométrica y temperatura (I2C) |
| [CME6005](./Librerias/CME6005/) | v2.0.0 | Receptor de señal horaria WWVB / 60 kHz |
| [DHT11](./Librerias/DHT11/) | v2.0.0 | Sensor de temperatura y humedad |
| [DS3231 (RTC_Module)](./Librerias/DS3231\(RTC_Module\)/) | v2.1.1 | Módulo de reloj de tiempo real (RTC) |
| [GC9A01](./Librerias/GC9A01/) | v1.0.0 | Pantalla TFT LCD redonda GC9A01 de 240x240 (SPI) |
| [HC05](./Librerias/HC05/) | v2.0.0 | Módulo Bluetooth (UART) |
| [ILI9341](./Librerias/ILI9341/) | v2.0.1 | Pantalla TFT LCD ILI9341 para STM32 en general |
| [ILI9341_Disc1](./Librerias/ILI9341_Disc1/) | v2.0.0 | Pantalla TFT LCD ILI9341 para STM32F429-Discovery |
| [LIS3DH](./Librerias/LIS3DH/) | v1.0.0 | Acelerómetro de 3 ejes (I2C) |
| [MAX7219](./Librerias/MAX7219/) | v3.0.0 | Control de matrices de LEDs y displays de 7 segmentos |
| [MPU6050](./Librerias/MPU6050/) | v2.1.0 | Acelerómetro y giroscopio de 6 ejes |
| [NEO_6M](./Librerias/NEO_6M/) | v2.0.0 | Módulo GPS NEO-6M |
| [NV3007](./Librerias/NV3007/) | v1.0.1 | Pantalla TFT LCD NV3007 de 142x428 (SPI) |
| [PN7160](./Librerias/PN7160/) | v1.0.0 | Controlador NFC PN7160/PN7161 (I2C/SPI) |
| [PWM_Module (PCA9685)](./Librerias/PCA9685/) | v2.2.0 | Módulo PWM de 16 canales por I2C |
| [Si7021](./Librerias/Si7021/) | v2.1.0 | Sensor de temperatura y humedad (I2C) |
| [SSD1306](./Librerias/SSD1306/) | v2.1.0 | Pantalla OLED SSD1306 por I2C |
| [SSD1681](./Librerias/SSD1681/) | v1.0.0 | Pantalla e-paper SSD1680/SSD1681/SSD1683 (SPI) |
| [SX1262](./Librerias/SX1262/) | v2.2.0 | Módulo de radiofrecuencia para LoRa y FSK |
| [W25Q](./Librerias/W25Q/) | v1.0.0 | Memoria Flash NOR Winbond W25Qxx (SPI) |
| [WS2812](./Librerias/WS2812/) | v1.0.0 | Tira de LEDs RGB direccionables WS2812/WS2812B (SPI) |

---

## **Proyectos Disponibles**

| Proyecto | Versión | Plataforma | Descripción |
|----------|---------|------------|-------------|
| [3-band_Equalizer](./Projects/3-band_Equalizer/) | — | STM32F446 | Ecualizador de audio de 3 bandas con filtros FIR (ADC → DAC) |
| [4DOF_RobotArm](./Projects/4DOF_RobotArm/) | — | STM32F411 | Brazo robótico KUKA de 4 GDL con cinemática directa e inversa |
| [ClockWithMenu](./Projects/ClockWithMenu/) | — | STM32F103 | Reloj con menús, alarma y monitorización ambiental |
| [KeypadWithAdvancedDisplay](./Projects/KeypadWithAdvancedDisplay/) | — | STM32F103 | Teclado matricial 4x4 con interfaz de terminal ANSI por UART |
| [MorseTrainer](./Projects/MorseTrainer/) | v1.0.0 | STM32F411 | Entrenador de código Morse (método Koch + Farnsworth) con OLED y buzzer |
| [UARTToMorseCode](./Projects/UARTToMorseCode/) | — | STM32F103 | Traductor de texto por UART a código Morse con LED y buzzer |

---

## **Estructura del Repositorio**

```
STM32/
├── Librerias/               # Librerías para periféricos y módulos externos
│   ├── AHT10/               # Sensor de temperatura y humedad
│   ├── ANSII_Codes/         # Códigos de escape ANSI
│   ├── BME688/              # Sensor de gas, presión, temperatura y humedad
│   ├── BMP280/              # Sensor de presión y temperatura
│   ├── CME6005/             # Receptor de señal horaria WWVB/60 kHz
│   ├── DHT11/               # Sensor de temperatura y humedad
│   ├── DS3231(RTC_Module)/  # Módulo de reloj de tiempo real
│   ├── GC9A01/              # Pantalla TFT LCD redonda GC9A01 de 240x240 por SPI
│   ├── HC05/                # Módulo bluetooth
│   ├── ILI9341_Disc1/       # Pantalla TFT LCD para STM32F429-Discovery
│   ├── LIS3DH/              # Acelerómetro de 3 ejes
│   ├── MAX7219/             # Control de matrices de LEDs / 7 segmentos
│   ├── MPU6050/             # Acelerómetro y giroscopio
│   ├── NEO_6M/              # Módulo GPS
│   ├── NV3007/              # Pantalla TFT LCD NV3007 de 142x428 por SPI
│   ├── PN7160/              # Controlador NFC PN7160/PN7161 por I2C/SPI
│   ├── PWM_Module/          # Módulo PWM PCA9685 de 16 canales por I2C
│   ├── Si7021/              # Sensor de temperatura y humedad
│   ├── SSD1681/             # Pantalla e-paper SSD1680/SSD1681/SSD1683 por SPI
│   ├── SX1262/              # Módulo de radiofrecuencia LoRa
│   ├── W25Q/                # Memoria Flash NOR W25Qxx por SPI
│   └── WS2812/              # Tira de LEDs RGB WS2812 por SPI
│
├── ExamplesLibraries/       # Ejemplos prácticos de uso de las librerías
│   ├── MAX7219_Example/
│   ├── MPU6050_Example/
│   ├── PCA9685_Example/
│   ├── RTC_Example/
│   ├── SI7021_Example/
│   └── SX1262/
│
├── Projects/                # Proyectos varios
│   ├── 3-band_Equalizer/    # Ecualizador de audio de 3 bandas (FIR)
│   ├── 4DOF_RobotArm/       # Brazo robótico KUKA de 4 GDL
│   ├── ClockWithMenu/       # Reloj con menús y alarma
│   ├── KeypadWithAdvancedDisplay/  # Teclado matricial con terminal ANSI
│   ├── MorseTrainer/        # Entrenador de código Morse
│   └── UARTToMorseCode/     # Traductor de UART a Morse
│
├── PerifericosBasicos/      # Uso de periféricos básicos
│   ├── ADC/
│   │   ├── ADC_Polling/
│   │   ├── ADC_Interrupt/
│   │   ├── ADC_DMA/
│   │   └── ADC_DMA_Multichannel/
│   ├── ButtonToggleLed/
│   ├── EXTI/
│   ├── HelloWorld/
│   ├── I2C/
│   ├── MatrixKeypad/
│   ├── PWM/
│   ├── ServomotorPotentiometer/
│   ├── SPI/
│   ├── StepperWithTimer/
│   ├── TimerInterrupt/
│   ├── UART/
│   └── USB-CDC/
│
├── LICENSE.md               # Licencia del proyecto
├── README.md                # Este archivo
└── .gitignore
```

---

## **Requisitos Previos**

- STM32CubeIDE **1.19**, la versión fijada para todos los proyectos.
- Microcontrolador STM32 (dependiendo del ejemplo o librería).
- Conocimiento básico de C y sistemas embebidos.

---

## **Cómo Empezar**

1. **Clona el repositorio:**
   ```bash
   git clone https://github.com/Darcko123/STM32.git
   ```
2. **Navega a la carpeta deseada:**
   ```bash
   cd STM32/.../...
   ```
3. **Abre el ejemplo correspondiente en tu entorno de desarrollo.**
4. **Compila y sube el código a tu microcontrolador STM32.**

---

## **Licencia**

Este proyecto está bajo la licencia **MIT**. Consulta el archivo [LICENSE](./LICENSE.md) para más detalles.

---

## **Contacto**

Si tienes alguna duda o sugerencia, no dudes en ponerte en contacto:
- **Autor:** Daniel Ruiz
- **Correo:** daniel18052002@yahoo.com
