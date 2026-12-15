# Librería para la pantalla TFT LCD redonda GC9A01 en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32%20(HAL)-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32-32-bit-arm-cortex-mcus.html)
[![Version](https://img.shields.io/badge/Version-1.0.0-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/GC9A01)
[![Protocol](https://img.shields.io/badge/Protocol-SPI-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/GC9A01)

---

## Tabla de Contenidos
- [Librería para la pantalla TFT LCD redonda GC9A01 en STM32](#librería-para-la-pantalla-tft-lcd-redonda-gc9a01-en-stm32)
  - [Tabla de Contenidos](#tabla-de-contenidos)
  - [Descripción](#descripción)
  - [Características](#características)
  - [Pinout y Conexiones](#pinout-y-conexiones)
    - [Alimentación](#alimentación)
    - [Bus SPI](#bus-spi)
    - [GPIO de Control](#gpio-de-control)
  - [Configuración SPI](#configuración-spi)
    - [Parámetros en STM32CubeIDE / CubeMX](#parámetros-en-stm32cubeide--cubemx)
    - [Baud Rate recomendado](#baud-rate-recomendado)
    - [Tabla de preescaladores](#tabla-de-preescaladores)
  - [Instalación](#instalación)
  - [Uso Básico](#uso-básico)
    - [1. Inicialización](#1-inicialización)
    - [2. Dibujo en pantalla](#2-dibujo-en-pantalla)
    - [3. Texto en pantalla](#3-texto-en-pantalla)
    - [4. Orientación](#4-orientación)
  - [Panel redondo y área visible](#panel-redondo-y-área-visible)
    - [Inversión de color](#inversión-de-color)
  - [API Reference](#api-reference)
    - [1. Tipos de Datos](#1-tipos-de-datos)
      - [`GC9A01_Status_t` - Estados de Retorno](#gc9a01_status_t---estados-de-retorno)
      - [`GC9A01_Orientation_t` - Orientaciones de Pantalla](#gc9a01_orientation_t---orientaciones-de-pantalla)
    - [2. Funciones Públicas](#2-funciones-públicas)
      - [`GC9A01_Init()` - Inicialización del Driver](#gc9a01_init---inicialización-del-driver)
      - [`GC9A01_DeInit()` - Desinicialización del Driver](#gc9a01_deinit---desinicialización-del-driver)
      - [`GC9A01_GetWidth()` / `GC9A01_GetHeight()` - Geometría Activa](#gc9a01_getwidth--gc9a01_getheight---geometría-activa)
      - [`GC9A01_IsVisible()` - Píxel Visible en el Panel Redondo](#gc9a01_isvisible---píxel-visible-en-el-panel-redondo)
      - [`GC9A01_Rotate()` - Rotar Pantalla](#gc9a01_rotate---rotar-pantalla)
      - [`GC9A01_InvertDisplay()` - Inversión de Color](#gc9a01_invertdisplay---inversión-de-color)
      - [`GC9A01_DisplayOn()` / `GC9A01_DisplayOff()` - Encendido y Apagado](#gc9a01_displayon--gc9a01_displayoff---encendido-y-apagado)
      - [`GC9A01_WritePixel()` / `GC9A01_DrawPixel()` - Escribir Píxel](#gc9a01_writepixel--gc9a01_drawpixel---escribir-píxel)
      - [`GC9A01_FillScreen()` - Rellenar Pantalla](#gc9a01_fillscreen---rellenar-pantalla)
      - [`GC9A01_DrawLine()` - Dibujar Línea](#gc9a01_drawline---dibujar-línea)
      - [`GC9A01_DrawFastVLine()` / `GC9A01_DrawFastHLine()` - Líneas Rápidas](#gc9a01_drawfastvline--gc9a01_drawfasthline---líneas-rápidas)
      - [`GC9A01_DrawRectangle()` - Dibujar Rectángulo](#gc9a01_drawrectangle---dibujar-rectángulo)
      - [`GC9A01_WriteFilledRectangle()` / `GC9A01_DrawFilledRectangle()` - Rectángulo Relleno](#gc9a01_writefilledrectangle--gc9a01_drawfilledrectangle---rectángulo-relleno)
      - [`GC9A01_DrawTriangle()` / `GC9A01_DrawFilledTriangle()` - Triángulos](#gc9a01_drawtriangle--gc9a01_drawfilledtriangle---triángulos)
      - [`GC9A01_DrawEllipse()` / `GC9A01_DrawFilledEllipse()` - Elipses](#gc9a01_drawellipse--gc9a01_drawfilledellipse---elipses)
      - [`GC9A01_DrawCircle()` / `GC9A01_DrawFilledCircle()` - Círculos](#gc9a01_drawcircle--gc9a01_drawfilledcircle---círculos)
      - [`GC9A01_DrawArc()` / `GC9A01_DrawFilledArc()` - Arcos](#gc9a01_drawarc--gc9a01_drawfilledarc---arcos)
      - [`GC9A01_DrawRoundRect()` / `GC9A01_DrawFilledRoundRect()` - Rectángulos Redondeados](#gc9a01_drawroundrect--gc9a01_drawfilledroundrect---rectángulos-redondeados)
      - [`GC9A01_DrawBitmap()` - Dibujar Bitmap](#gc9a01_drawbitmap---dibujar-bitmap)
      - [`GC9A01_Putc()` - Renderizar Carácter](#gc9a01_putc---renderizar-carácter)
      - [`GC9A01_Puts()` - Renderizar Cadena](#gc9a01_puts---renderizar-cadena)
      - [`GC9A01_GetStringSize()` - Tamaño de Cadena](#gc9a01_getstringsize---tamaño-de-cadena)
  - [Colores Predefinidos](#colores-predefinidos)
  - [Licencia](#licencia)
  - [Changelog](#changelog)
    - [\[1.0.0\] - 14-12-2026](#100---14-12-2026)
      - [Added](#added)

---

## Descripción

Driver en C para el controlador LCD **GC9A01** sobre interfaz **SPI de 4 hilos** (SCK, MOSI, CS y un pin DC dedicado para distinguir comando de dato), pensado para los módulos **redondos IPS de 1.28" y 240×240 píxeles**. Es la traducción a **STM32 HAL** de la librería `Arduino_GC9A01` del proyecto [Arduino_GFX](https://github.com/moononournation/Arduino_GFX), conservando sus primitivas de dibujo.

Proporciona una API completa para inicialización, control de orientación, primitivas de dibujo (píxeles, líneas, rectángulos, triángulos, elipses, arcos y bitmaps), renderizado de texto con las fuentes de `lcd_fonts.h` y una utilidad para saber si un píxel cae dentro del círculo visible del panel. Los pines CS, DC y RST son configurables en tiempo de ejecución, por lo que la librería no está atada a ninguna placa de desarrollo en particular.

La secuencia de inicialización es la de `gc9a01_init_operations` (`Arduino_GC9A01.h`), almacenada como tabla de registros y reproducida en una única transacción SPI.

> [!IMPORTANT]
> El framebuffer es un cuadrado de **240×240**, pero el cristal es **redondo**: solo se ven los píxeles que cumplen (x − 119.5)² + (y − 119.5)² ≤ 120². Lo que se dibuja en las esquinas se escribe en la GRAM pero no aparece en pantalla. Ver [Panel redondo y área visible](#panel-redondo-y-área-visible).

El formato de color es **RGB565 (16 bits por píxel)**, fijado por el comando `0x3A = 0x05` dentro de la secuencia de inicialización. El panel tiene el orden de color **BGR**, que el driver activa en `MADCTL` en cada rotación.

---

## Características

- **Driver solo-escritura sobre SPI de 4 hilos**: usa un pin DC dedicado para distinguir comando de dato. El panel nunca se lee, por lo que el periférico SPI puede configurarse como *Transmit Only Master* y liberar el pin MISO para otro uso.
- **Secuencia de inicialización de Arduino_GFX**: los registros de `gc9a01_init_operations` (habilitación de registros internos `0xFE`/`0xEF`, potencia, gamma `0xF0`–`0xF3` y GIP) se guardan como tabla (`GC9A01_InitTable`) y se reproducen con CS bajo de principio a fin, rematados con `SLPOUT` y `DISPON`.
- **Validación de la configuración SPI en `GC9A01_Init()`**: el panel no da ninguna señal de error cuando el bus está mal configurado (se queda negro con el backlight encendido, indistinguible de un fallo de cableado). El driver comprueba el tamaño de trama (8 bits), el orden de bits (MSB first) y el modo SPI (0 o 3) y devuelve `GC9A01_INVALID_PARAM` si no se cumplen.
- **Rellenos eficientes por ráfagas**: la ventana de direccionamiento se abre una vez (`CASET`/`RASET`/`RAMWR`) y los píxeles viajan en una única transacción SPI con CS bajo, en bloques de 64 píxeles, sin conmutar CS por píxel.
- **Caché de la ventana de direccionamiento**: si la ventana pedida coincide con la anterior, se omiten `CASET`/`RASET` y solo se envía `RAMWR`.
- **Primitivas de dibujo completas**: píxeles, líneas (Bresenham) con variantes rápidas horizontal/vertical, rectángulos (contorno y relleno), rectángulos de esquinas redondeadas, triángulos (contorno y relleno por scanline), elipses (algoritmo de punto medio de Zingl), arcos/sectores de anillo entre dos ángulos (contorno y relleno) y bitmaps monocromos de 1 bit por píxel.
- **Utilidad para el panel redondo**: `GC9A01_IsVisible()` indica si un píxel cae dentro del círculo visible, con aritmética entera.
- **Paleta de 147 colores predefinidos** en formato RGB565 basada en el estándar de nombres de color X11/CSS, generada con la macro pública `RGB565(r, g, b)`. Incluye también `RGB16TO24(c)` para expandir un color RGB565 de vuelta a RGB888.
- **Renderizado de texto**: `GC9A01_Putc()` / `GC9A01_Puts()` con las fuentes de `lcd_fonts.h` (`LCD_Font_7x10`, `LCD_Font_11x18`, `LCD_Font_16x26`), con saltos de línea, retorno de carro, fondo opaco y salto de línea automático al llegar al borde. `GC9A01_GetStringSize()` calcula el tamaño de una cadena para centrarla.
- **Cuatro orientaciones de pantalla**: Portrait 0°/180° y Landscape 90°/270° configurables en tiempo de ejecución con `GC9A01_Rotate()`.
- **Manejo robusto de errores**: retornos `GC9A01_Status_t` en todas las funciones públicas con valores específicos para error de transmisión, timeout, módulo no inicializado y parámetro inválido.
- **Portabilidad HAL**: solo requiere `main.h` (que incluye el HAL de STM32 correspondiente) y `lcd_fonts.h` para compilar. Los pines CS, DC y RST se pasan como parámetros a `GC9A01_Init()`, por lo que no hay nada que editar en la librería para adaptarla a otra placa o distribución de pines.

---

## Pinout y Conexiones

Los pines de control **no están definidos como macros**: se pasan como argumentos a `GC9A01_Init()`, por lo que puedes usar cualquier puerto/pin GPIO libre de tu placa.

```c
GC9A01_Status_t GC9A01_Init(SPI_HandleTypeDef* hspi,
                            GPIO_TypeDef* CS_GPIOx,  uint16_t CS_Pin,
                            GPIO_TypeDef* DC_GPIOx,  uint16_t DC_Pin,
                            GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin);
```

### Alimentación

| Pin del módulo | Descripción | Observaciones |
|----------------|-------------|---------------|
| **VCC**  | Alimentación del módulo | Las líneas lógicas del GC9A01 son de **3.3 V**. Algunos módulos traen regulador y aceptan 5 V en VCC; si el tuyo no lo trae, aliméntalo desde los 3.3 V del STM32 |
| **GND**  | Tierra | Común con el STM32 |
| **BLK / BL** *(si existe)* | Retroiluminación | **No gestionada por la librería**. Conéctala a 3.3 V para brillo fijo, o a un pin `GPIO_OUTPUT` / canal PWM (TIM) si quieres controlarla desde el código. En muchos módulos de 1.28" no existe y el backlight va siempre encendido |

### Bus SPI

| Pin del módulo | Dirección | Descripción | Configuración CubeMX |
|----------------|-----------|-------------|----------------------|
| **SCL / SCK**  | Input (al panel) | Reloj SPI | Configurado por el periférico SPI |
| **SDA / MOSI** | Input (al panel) | Datos del STM32 hacia el panel | Configurado por el periférico SPI |
| **MISO / SDO** | — | **No se usa** | La librería nunca lee del panel; el pin puede quedar libre |

> [!NOTE]
> El driver solo escribe (`HAL_SPI_Transmit`). Por eso puedes configurar el periférico como **Transmit Only Master** y liberar el pin MISO para otro uso. **Full-Duplex Master** también funciona sin cambios en el código.

### GPIO de Control

| Pin del módulo | Dirección | Descripción | Tipo GPIO | Output Level inicial | Output Type | Pull-up/Pull-down | Maximum Output Speed | Etiqueta CubeMX sugerida |
|----------------|-----------|-------------|-----------|----------------------|-------------|-------------------|----------------------|--------------------------|
| **CS**  | Output | Chip Select por software | `GPIO_OUTPUT` | **High** | Push-Pull | No pull-up and no pull-down | **Very High** | `LCD_CS` |
| **DC / RS** | Output | Selección Comando (0) / Dato (1) | `GPIO_OUTPUT` | Indiferente (Low) | Push-Pull | No pull-up and no pull-down | **Very High** | `LCD_DC` |
| **RST / RES** | Output | Reset por hardware del panel | `GPIO_OUTPUT` | **High** | Push-Pull | No pull-up and no pull-down | Low | `LCD_RST` |

> [!IMPORTANT]
> **CS** y **DC** deben configurarse con *Maximum Output Speed* = **Very High**. Ambos conmutan alrededor de cada byte de comando enviado, y con velocidad de salida baja el flanco puede llegar tarde respecto al reloj SPI y hacer que el panel interprete un dato como comando (síntoma típico: pantalla en blanco o con basura tras el `Init`).

> [!NOTE]
> **RST es obligatorio.** `GC9A01_Init()` retorna `GC9A01_INVALID_PARAM` si se le pasa `NULL` o pin `0`; no existe camino de reset por software. La secuencia aplicada es: HIGH → 200 ms → LOW → 200 ms → HIGH → 200 ms (`GC9A01_RST_DELAY`), los mismos tiempos que `Arduino_GC9A01`.

---

## Configuración SPI

### Parámetros en STM32CubeIDE / CubeMX

| Parámetro | Valor | Notas |
|-----------|-------|-------|
| **Mode** | Transmit Only Master *(o Full-Duplex Master)* | La librería solo transmite |
| **Hardware NSS Signal** | Disable | El CS se gestiona por software desde la librería |
| **Frame Format** | Motorola | — |
| **Data Size** | 8 Bits | El driver envía byte a byte (comandos y datos RGB565 en dos bytes, MSB primero) |
| **First Bit** | MSB First | Obligatorio |
| **Prescaler (Baud Rate)** | Ver [tabla](#tabla-de-preescaladores) | Objetivo ≈ **10 – 25 Mbit/s** |
| **Clock Polarity (CPOL)** | Low | **Modo SPI 0** |
| **Clock Phase (CPHA)** | 1 Edge | **Modo SPI 0** |
| **CRC Calculation** | Disabled | No utilizado |
| **NSSP Mode** *(si aparece)* | Disabled | Solo aplica con NSS por hardware |

> [!IMPORTANT]
> Usa el **Modo SPI 0** (CPOL = Low, CPHA = 1 Edge). `GC9A01_Init()` también acepta el modo 3 (CPOL = High, CPHA = 2 Edge), porque ambos muestrean en el flanco de subida, y devuelve `GC9A01_INVALID_PARAM` con los modos 1 y 2.

### Baud Rate recomendado

| Etapa | Velocidad | Motivo |
|-------|-----------|--------|
| **Puesta en marcha / depuración** | **5 – 10 Mbit/s** | Tolera cables dupont largos y protoboard. Úsala para validar el cableado la primera vez |
| **Operación normal (recomendado)** | **≈ 12 – 25 Mbit/s** | Mejor relación velocidad/robustez con PCB o cables cortos (< 10 cm). El proyecto de ejemplo usa 12.5 Mbit/s |
| **Máximo práctico** | **≈ 40 – 50 Mbit/s** | Solo con PCB, pistas cortas y GND sólido |

> [!NOTE]
> **Dónde se nota el baud rate:** los rellenos (`GC9A01_FillScreen()`, rectángulos, elipses y arcos rellenos, líneas rápidas, texto) viajan en ráfagas de 128 bytes, así que su tiempo baja casi en proporción a la frecuencia del bus. Las primitivas que van píxel a píxel (líneas diagonales, contornos de elipse, bitmaps) abren una ventana `CASET`/`RASET`/`RAMWR` por píxel con una llamada a `HAL_SPI_Transmit()` por byte: ahí domina el *overhead* de CPU y subir el reloj apenas las acelera.

> [!WARNING]
> Si al aumentar el baud rate aparecen píxeles con color incorrecto, franjas o la pantalla queda en blanco, **baja un escalón el preescalador** (mitad de frecuencia) antes de sospechar del código. Es el síntoma clásico de integridad de señal en el cableado.

### Tabla de preescaladores

La frecuencia del bus es `f_SPI = f_PCLK / Prescaler`, donde `f_PCLK` es el reloj del bus APB al que está conectado el periférico (APB2 para SPI1/SPI4/SPI5/SPI6, APB1 para SPI2/SPI3 en la mayoría de familias STM32). CubeMX muestra el resultado en tiempo real en el campo *Baud Rate*.

| Prescaler | f_PCLK = 42 MHz | f_PCLK = 50 MHz | f_PCLK = 84 MHz | f_PCLK = 90 MHz | f_PCLK = 100 MHz |
|-----------|-----------------|-----------------|-----------------|-----------------|------------------|
| **/2**  | 21.0 Mbit/s ✅ | 25.0 Mbit/s ✅ | 42.0 Mbit/s ⚠️ | 45.0 Mbit/s ⚠️ | 50.0 Mbit/s ⚠️ |
| **/4**  | 10.5 Mbit/s ✅ | 12.5 Mbit/s ✅ | 21.0 Mbit/s ✅ | 22.5 Mbit/s ✅ | 25.0 Mbit/s ✅ |
| **/8**  | 5.25 Mbit/s 🔹 | 6.25 Mbit/s 🔹 | 10.5 Mbit/s ✅ | 11.25 Mbit/s ✅ | 12.5 Mbit/s ✅ |
| **/16** | 2.625 Mbit/s 🔹 | 3.125 Mbit/s 🔹 | 5.25 Mbit/s 🔹 | 5.625 Mbit/s 🔹 | 6.25 Mbit/s 🔹 |
| **/32** | 1.31 Mbit/s | 1.56 Mbit/s | 2.625 Mbit/s 🔹 | 2.8125 Mbit/s 🔹 | 3.125 Mbit/s 🔹 |

**Leyenda:** ✅ recomendado · 🔹 lento pero seguro (depuración) · ⚠️ solo con PCB y cableado corto

**Ejemplos concretos:**

| MCU / periférico | f_PCLK | Prescaler sugerido | Baud Rate resultante |
|------------------|--------|--------------------|----------------------|
| STM32F411 @ 100 MHz — SPI2 (APB1) *(proyecto de ejemplo)* | 50 MHz | **/4** | 12.5 Mbit/s |
| STM32F411 @ 100 MHz — SPI1 (APB2) | 100 MHz | **/4** | 25 Mbit/s |
| STM32F407 @ 168 MHz — SPI1 (APB2) | 84 MHz | **/4** | 21 Mbit/s |
| STM32F407 @ 168 MHz — SPI2/SPI3 (APB1) | 42 MHz | **/2** | 21 Mbit/s |
| STM32F103 @ 72 MHz — SPI1 (APB2) | 72 MHz | **/4** | 18 Mbit/s |

---

## Instalación

1. Copia `GC9A01.c`, `GC9A01.h`, `lcd_fonts.h` y `lcd_fonts.c` a tu proyecto (ej: `Librerias/GC9A01/`).
2. Incluye la librería en tu `main.c` o archivo principal:
   ```c
   #include "GC9A01.h"
   ```
3. Configura el SPI y los GPIO como se describe en [Configuración SPI](#configuración-spi).
4. Genera código y compila.

> [!IMPORTANT]
> **`lcd_fonts.h` y `lcd_fonts.c` son obligatorios**: `GC9A01.h` incluye `lcd_fonts.h` para definir el tipo `LCD_FontDef_t` que usan `GC9A01_Putc()` y `GC9A01_Puts()`, y `lcd_fonts.c` contiene los datos de las fuentes. Ambos archivos están incluidos en esta carpeta (`Librerias/GC9A01/`) y son idénticos a los de `NV3007`, `ILI9341` e `ILI9341_Disc1`: si usas varios de estos drivers en el mismo proyecto, añade una sola copia.

---

## Uso Básico

### 1. Inicialización

```c
/* Pines de control del panel: se pasan como parámetros, no hay macros que editar */
#define LCD_CS_GPIO_Port   GPIOB
#define LCD_CS_Pin         GPIO_PIN_12
#define LCD_DC_GPIO_Port   GPIOA
#define LCD_DC_Pin         GPIO_PIN_2
#define LCD_RST_GPIO_Port  GPIOA
#define LCD_RST_Pin        GPIO_PIN_1

/* Después de HAL_Init(), MX_GPIO_Init() y MX_SPIx_Init() */
if (GC9A01_Init(&hspi2,
                LCD_CS_GPIO_Port,  LCD_CS_Pin,
                LCD_DC_GPIO_Port,  LCD_DC_Pin,
                LCD_RST_GPIO_Port, LCD_RST_Pin) != GC9A01_OK)
{
    Error_Handler();
}

GC9A01_FillScreen(GC9A01_COLOR_BLACK);  /* Pantalla en negro (RGB565) */
```

> [!IMPORTANT]
> `MX_GPIO_Init()` debe ejecutarse **antes** que `GC9A01_Init()`, ya que el reset por hardware y el primer `CS = HIGH` se aplican dentro de la inicialización de la librería.

> [!NOTE]
> Tras `GC9A01_Init()` la pantalla queda encendida en `GC9A01_Orientation_Portrait_1` (`MADCTL = 0x08`). El contenido de la GRAM tras el reset es indefinido: llama a `GC9A01_FillScreen()` antes de dibujar para no ver basura de fondo.

> [!TIP]
> `GC9A01_Init()` valida la configuración del periférico SPI y devuelve `GC9A01_INVALID_PARAM` si el tamaño de trama no es de 8 bits, si no es MSB First, o si el modo SPI no es 0 ni 3. Un bus mal configurado deja el panel en negro con el backlight encendido, síntoma indistinguible de un fallo de cableado; esta comprobación lo descarta de entrada.

---

### 2. Dibujo en pantalla

```c
/* Limpiar la pantalla con color negro */
GC9A01_FillScreen(GC9A01_COLOR_BLACK);

/* Dibujar un píxel rojo en el centro */
GC9A01_DrawPixel(120, 120, GC9A01_COLOR_RED);

/* Dibujar una línea azul de lado a lado (diámetro) */
GC9A01_DrawLine(0, 120, 239, 120, GC9A01_COLOR_BLUE);

/* Dibujar una línea vertical/horizontal rápida (sin Bresenham) */
GC9A01_DrawFastVLine(120, 0, 240, GC9A01_COLOR_GRAY);
GC9A01_DrawFastHLine(0, 120, 240, GC9A01_COLOR_GRAY);

/* Contorno y relleno de un rectángulo (dentro del círculo visible) */
GC9A01_DrawRectangle(50, 50, 140, 140, GC9A01_COLOR_GREEN);
GC9A01_DrawFilledRectangle(70, 70, 100, 100, GC9A01_COLOR_YELLOW);

/* Rectángulo con esquinas redondeadas (radio = 12) */
GC9A01_DrawRoundRect(60, 90, 120, 60, 12, GC9A01_COLOR_ORANGE);
GC9A01_DrawFilledRoundRect(60, 90, 120, 60, 12, GC9A01_COLOR_ORANGE);

/* Contorno del borde del panel y círculo relleno en el centro (elipse con rx == ry) */
GC9A01_DrawEllipse(120, 120, 119, 119, GC9A01_COLOR_CYAN);
GC9A01_DrawFilledEllipse(120, 120, 30, 30, GC9A01_COLOR_MAGENTA);

/* Contorno y relleno de un triángulo */
GC9A01_DrawTriangle(120, 30, 40, 180, 200, 180, GC9A01_COLOR_RED);
GC9A01_DrawFilledTriangle(120, 60, 70, 160, 170, 160, GC9A01_COLOR_BLUE);

/* Contorno y relleno de una elipse */
GC9A01_DrawEllipse(120, 120, 90, 50, GC9A01_COLOR_DODGERBLUE);
GC9A01_DrawFilledEllipse(120, 120, 40, 80, GC9A01_COLOR_GOLD);

/* Indicador tipo "gauge": anillo de fondo y arco de valor de 135° a 270° */
GC9A01_DrawFilledArc(120, 120, 115, 100, 135.0f, 45.0f, GC9A01_COLOR_DARKSLATEGRAY);
GC9A01_DrawFilledArc(120, 120, 115, 100, 135.0f, 270.0f, GC9A01_COLOR_LIMEGREEN);

/* Bitmap monocromo de 1 bit por píxel */
GC9A01_DrawBitmap(112, 112, icon_16x16, 16, 16, GC9A01_COLOR_WHITE);
```

> [!NOTE]
> Todas las primitivas recortan automáticamente contra el **cuadrado** de 240×240: lo que cae fuera se descarta silenciosamente (igual que en Arduino_GFX), sin devolver error. El recorte **no** tiene en cuenta el círculo visible: lo dibujado en las esquinas se escribe pero no se ve. Usa `GC9A01_IsVisible()` para comprobarlo.

---

### 3. Texto en pantalla

```c
/* Un carácter */
GC9A01_Putc(60, 110, 'A', &LCD_Font_11x18, GC9A01_COLOR_WHITE, GC9A01_COLOR_BLACK);

/* Una cadena con salto de línea.
 * '\n' avanza a la siguiente línea volviendo a x=60 (la posición x inicial).
 * La secuencia '\n'+'\r' avanza a la siguiente línea y reinicia a columna 0. */
GC9A01_Puts(60, 100, "Hola STM32\nGC9A01", &LCD_Font_11x18,
            GC9A01_COLOR_YELLOW, GC9A01_COLOR_BLACK);

/* Centrar una cadena en el panel */
uint16_t w, h;
GC9A01_GetStringSize("Texto", &LCD_Font_11x18, &w, &h);
GC9A01_Puts((GC9A01_GetWidth() - w) / 2, (GC9A01_GetHeight() - h) / 2, "Texto",
            &LCD_Font_11x18,
            GC9A01_COLOR_YELLOW, GC9A01_COLOR_BLACK);
```

| Función | Descripción |
|---------|-------------|
| `GC9A01_Putc(x, y, c, font, fg, bg)` | Dibuja `c` en la celda de la esquina superior izquierda `(x, y)`. Los caracteres fuera de 32..126 se ignoran y devuelven `GC9A01_OK` |
| `GC9A01_Puts(x, y, str, font, fg, bg)` | Dibuja la cadena `str`. `'\n'` baja una línea (`FontHeight + 1` px) y vuelve a la columna `x`; `"\n\r"` vuelve a la columna 0; un `'\r'` suelto se ignora |
| `GC9A01_GetStringSize(str, font, &w, &h)` | Calcula el ancho (`FontWidth` × nº de caracteres) y el alto (`FontHeight`) de `str` en una sola línea. Si algún puntero es `NULL` no escribe nada |

El tipo de fuente es `LCD_FontDef_t` (`lcd_fonts.h`) y las fuentes disponibles son `LCD_Font_7x10`, `LCD_Font_11x18` y `LCD_Font_16x26`. Como el ancho máximo de una fuente de este tipo es de 16 px, el driver rechaza con `GC9A01_INVALID_PARAM` cualquier fuente más ancha.

> [!NOTE]
> El texto se dibuja de **celda completa opaca**: cada píxel de la celda se escribe, con el color de primer plano si el bit correspondiente de la fuente está a 1 y con el de fondo si está a 0. El fondo es por tanto obligatorio: la celda anterior se sobreescribe por completo.

> [!TIP]
> En un panel redondo el ancho útil depende de la fila: cerca del borde superior o inferior una línea de texto pegada a `x = 0` queda fuera del círculo. Comprueba los extremos de la línea con `GC9A01_IsVisible()` o centra el texto como en el ejemplo anterior.

---

### 4. Orientación

```c
/* Girar la imagen 180° */
GC9A01_Rotate(GC9A01_Orientation_Portrait_2);

/* Geometría lógica activa (siempre 240x240 en este panel) */
uint16_t w = GC9A01_GetWidth();   /* 240 */
uint16_t h = GC9A01_GetHeight();  /* 240 */
```

| Orientación | Rotación | Resolución activa | MADCTL |
|-------------|----------|-------------------|--------|
| `Portrait_1`  | 0°   | 240 × 240 | `0x08` |
| `Portrait_2`  | 180° | 240 × 240 | `0xC8` |
| `Landscape_1` | 90°  | 240 × 240 | `0x68` |
| `Landscape_2` | 270° | 240 × 240 | `0xA8` |

> [!NOTE]
> El panel es cuadrado y la GRAM coincide con el cristal (240×240, sin offset), así que la rotación solo cambia `MADCTL`: no hay que recalibrar nada y el ancho/alto lógicos no cambian. Aun así, usa `GC9A01_GetWidth()` / `GC9A01_GetHeight()` en el código de aplicación en lugar de `GC9A01_WIDTH` / `GC9A01_HEIGHT`, igual que en el resto de drivers del repositorio.

---

## Panel redondo y área visible

El GC9A01 direcciona una GRAM de **240×240** sin ningún desplazamiento, pero el cristal es un círculo de 240 px de diámetro centrado en ella. Un píxel `(x, y)` es visible si:

```
(x − 119.5)² + (y − 119.5)² ≤ 120²
```

`GC9A01_IsVisible()` evalúa esa condición en enteros (multiplicada por 4: `(2x − 239)² + (2y − 239)² ≤ 240²`) y devuelve `false` también para coordenadas fuera del cuadrado. No depende de la rotación, porque el círculo está centrado en un panel cuadrado.

```c
/* Dibujar una marca solo si cae dentro del cristal */
if (GC9A01_IsVisible(x, y))
{
    GC9A01_DrawPixel(x, y, GC9A01_COLOR_WHITE);
}

/* Comprobar que una línea de texto cabe entera en el círculo */
uint16_t w, h;
GC9A01_GetStringSize("12:34", &LCD_Font_16x26, &w, &h);
bool cabe = GC9A01_IsVisible(x, y) && GC9A01_IsVisible(x + w - 1, y) &&
            GC9A01_IsVisible(x, y + h - 1) && GC9A01_IsVisible(x + w - 1, y + h - 1);
```

> [!NOTE]
> Las primitivas de dibujo **no** usan `GC9A01_IsVisible()`: recortan por rectángulo, que es lo que cuesta menos en el bus. Escribir en las esquinas no es un error, simplemente no se ve. `GC9A01_FillScreen()` sigue rellenando los 240×240 píxeles.

> [!TIP]
> Las dimensiones útiles más habituales dentro del círculo: el cuadrado inscrito mide 170×170 px (de `(35, 35)` a `(204, 204)`, ambos incluidos), y una franja horizontal centrada de alto `h` tiene un ancho de `2·√(120² − (h/2)²)` px.

### Inversión de color

Los módulos redondos de 1.28" montan un panel **IPS**, cuya polaridad de inversión va al revés que la de un TN: sin `INVON`, todos los colores salen en negativo. `GC9A01.h` define `GC9A01_IPS` a `1` por defecto, lo que hace que `GC9A01_Init()` deje el panel con `INVON` (equivalente a `ips = true` en los ejemplos de Arduino_GFX).

Si los colores salen **en negativo** (un fondo negro se ve blanco), define `GC9A01_IPS` a `0` antes de incluir la cabecera, o cámbialo en `GC9A01.h`.

> [!NOTE]
> Si el rojo y el azul salen intercambiados, el problema es el orden de color, no la inversión: el driver activa `MADCTL_BGR` en cada `GC9A01_Rotate()`, incluida la llamada interna de `GC9A01_Init()`.

---

## API Reference

### 1. Tipos de Datos

#### `GC9A01_Status_t` - Estados de Retorno

Enumeración que define todos los códigos de retorno posibles para las funciones de la librería.

```c
typedef enum {
    GC9A01_OK               = 0,  /**< Operación exitosa       */
    GC9A01_ERROR            = 1,  /**< Error en la operación   */
    GC9A01_TIMEOUT          = 2,  /**< Timeout en la operación */
    GC9A01_NOT_INITIALIZED  = 3,  /**< Módulo no inicializado  */
    GC9A01_INVALID_PARAM    = 4   /**< Parámetro inválido      */
} GC9A01_Status_t;
```

| Valor | Código | Significado |
|-------|--------|-------------|
| `GC9A01_OK` | 0 | Operación completada sin errores |
| `GC9A01_ERROR` | 1 | Fallo de transmisión SPI |
| `GC9A01_TIMEOUT` | 2 | Reservado: si `HAL_SPI_Transmit()` expira su timeout de 5000 ms, el driver devuelve `GC9A01_ERROR` |
| `GC9A01_NOT_INITIALIZED` | 3 | `GC9A01_Init()` no se llamó o falló |
| `GC9A01_INVALID_PARAM` | 4 | Puntero NULL, parámetro fuera de rango o configuración SPI inválida |

---

#### `GC9A01_Orientation_t` - Orientaciones de Pantalla

```c
typedef enum {
    GC9A01_Orientation_Portrait_1,    /**< Sin rotación          */
    GC9A01_Orientation_Portrait_2,    /**< Rotación 180°         */
    GC9A01_Orientation_Landscape_1,   /**< Rotación 90°          */
    GC9A01_Orientation_Landscape_2    /**< Rotación 270° (-90°)  */
} GC9A01_Orientation_t;
```

| Valor | Rotación | Resolución activa | MADCTL |
|-------|----------|-------------------|--------|
| `Portrait_1`  | 0°   | 240 × 240 | `0x08` (BGR) |
| `Portrait_2`  | 180° | 240 × 240 | `0xC8` (MY \| MX \| BGR) |
| `Landscape_1` | 90°  | 240 × 240 | `0x68` (MX \| MV \| BGR) |
| `Landscape_2` | 270° | 240 × 240 | `0xA8` (MY \| MV \| BGR) |

> [!NOTE]
> `GC9A01_Rotate()` valida el valor recibido y devuelve `GC9A01_INVALID_PARAM` si queda fuera de rango.

---

### 2. Funciones Públicas

#### `GC9A01_Init()` - Inicialización del Driver

Inicializa el panel GC9A01: valida los parámetros y la configuración del SPI, aplica el reset por hardware, reproduce la secuencia de inicialización, configura la inversión de color y `MADCTL`, y deja la pantalla encendida en `GC9A01_Orientation_Portrait_1`.

```c
GC9A01_Status_t GC9A01_Init(SPI_HandleTypeDef* hspi,
                            GPIO_TypeDef* CS_GPIOx,  uint16_t CS_Pin,
                            GPIO_TypeDef* DC_GPIOx,  uint16_t DC_Pin,
                            GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `hspi` | `SPI_HandleTypeDef*` | Handle del periférico SPI (obligatorio) |
| `CS_GPIOx`, `CS_Pin` | `GPIO_TypeDef*`, `uint16_t` | Puerto/pin del pin CS del panel (obligatorio) |
| `DC_GPIOx`, `DC_Pin` | `GPIO_TypeDef*`, `uint16_t` | Puerto/pin del pin DC (comando/dato) del panel (obligatorio) |
| `RST_GPIOx`, `RST_Pin` | `GPIO_TypeDef*`, `uint16_t` | Puerto/pin del pin RESET del panel (obligatorio) |

**Retorna**: `GC9A01_OK` si la inicialización fue exitosa; `GC9A01_INVALID_PARAM` si algún puntero es NULL, algún pin es `0`, o la configuración del SPI no es válida (trama de 8 bits, MSB first y modo SPI 0 o 3); `GC9A01_ERROR` si falla una transmisión SPI durante la secuencia de inicialización.

**Secuencia interna:**
1. Validación de parámetros y de la configuración del SPI (tamaño de trama, orden de bits y modo de reloj).
2. Registro de los pines CS/DC/RST indicados y `CS = HIGH`.
3. Reset por hardware: HIGH → 200 ms → LOW → 200 ms → HIGH → 200 ms.
4. Envío de `GC9A01_InitTable` en una única transacción SPI, seguido de `SLPOUT` (120 ms) y `DISPON` (20 ms).
5. `GC9A01_InvertDisplay(false)`, que envía `INVON` con el valor por defecto `GC9A01_IPS = 1`.
6. `MADCTL` explícito vía `GC9A01_Rotate(GC9A01_Orientation_Portrait_1)`: la secuencia no incluye `0x36` y sin él el panel queda en RGB, con el rojo y el azul intercambiados.

Si fallan los pasos 5 o 6, el driver vuelve a marcarse como no inicializado para no quedar a medio configurar.

---

#### `GC9A01_DeInit()` - Desinicialización del Driver

Apaga la pantalla (`DISPOFF` + `SLPIN`) y libera los handles internos (SPI y pines GPIO). No libera ni reserva memoria: la memoria sigue siendo responsabilidad del usuario.

```c
GC9A01_Status_t GC9A01_DeInit(void);
```

**Retorna**: el estado de `GC9A01_DisplayOff()` (`GC9A01_OK` o `GC9A01_ERROR`), o `GC9A01_NOT_INITIALIZED` si el driver no estaba inicializado. Los handles se liberan aunque el apagado falle.

---

#### `GC9A01_GetWidth()` / `GC9A01_GetHeight()` - Geometría Activa

Devuelven el ancho y el alto lógicos según la rotación en curso. En este panel cuadrado son siempre 240.

```c
uint16_t GC9A01_GetWidth(void);
uint16_t GC9A01_GetHeight(void);
```

---

#### `GC9A01_IsVisible()` - Píxel Visible en el Panel Redondo

Indica si un píxel cae dentro del círculo visible del panel. Ver [Panel redondo y área visible](#panel-redondo-y-área-visible).

```c
bool GC9A01_IsVisible(int16_t x, int16_t y);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x` | `int16_t` | Columna del píxel |
| `y` | `int16_t` | Fila del píxel |

**Retorna**: `true` si el píxel es visible; `false` si cae en una esquina oculta o fuera del cuadrado de 240×240. No requiere que el driver esté inicializado.

---

#### `GC9A01_Rotate()` - Rotar Pantalla

Envía el comando `MADCTL` al GC9A01 (con el bit BGR siempre activo) e invalida la caché de la ventana de direccionamiento.

```c
GC9A01_Status_t GC9A01_Rotate(GC9A01_Orientation_t orientation);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `orientation` | `GC9A01_Orientation_t` | Orientación deseada (en pasos de 90°) |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED` si el driver no está inicializado, `GC9A01_INVALID_PARAM` si la orientación queda fuera de rango, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_InvertDisplay()` - Inversión de Color

Activa o desactiva la inversión de color de la pantalla mediante `INVON` / `INVOFF`. La polaridad se invierte automáticamente según el valor de `GC9A01_IPS` definido en `GC9A01.h`: con `GC9A01_IPS = 1`, `false` envía `INVON` (colores correctos en un IPS) y `true` envía `INVOFF`.

```c
GC9A01_Status_t GC9A01_InvertDisplay(bool invert);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `invert` | `bool` | `true` para invertir los colores, `false` para restaurarlos |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED` si el driver no está inicializado, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DisplayOn()` / `GC9A01_DisplayOff()` - Encendido y Apagado

`GC9A01_DisplayOn()` sale del modo Sleep (`SLPOUT`, con 120 ms de espera) y habilita la salida (`DISPON`). `GC9A01_DisplayOff()` deshabilita la salida (`DISPOFF`) y entra en modo Sleep (`SLPIN`, con 120 ms de espera): el orden inverso evita el destello que produce cortar la alimentación con la salida de display todavía activa.

```c
GC9A01_Status_t GC9A01_DisplayOn(void);
GC9A01_Status_t GC9A01_DisplayOff(void);
```

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED` si el driver no está inicializado, `GC9A01_ERROR` si falla la transmisión SPI.

> [!NOTE]
> El modo Sleep conserva el contenido de la GRAM: tras `GC9A01_DisplayOn()` vuelve a verse lo que había. La retroiluminación no se apaga, porque la librería no la gestiona.

---

#### `GC9A01_WritePixel()` / `GC9A01_DrawPixel()` - Escribir Píxel

Escribe un píxel de color RGB565, recortándolo contra los límites de la pantalla. `GC9A01_DrawPixel()` es un alias de `GC9A01_WritePixel()`.

```c
GC9A01_Status_t GC9A01_WritePixel(int16_t x, int16_t y, uint16_t color);
GC9A01_Status_t GC9A01_DrawPixel(int16_t x, int16_t y, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x` | `int16_t` | Columna del píxel |
| `y` | `int16_t` | Fila del píxel |
| `color` | `uint16_t` | Color en formato RGB565 |

**Retorna**: `GC9A01_OK` (también si el píxel cae fuera de pantalla, en cuyo caso se descarta silenciosamente), `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_FillScreen()` - Rellenar Pantalla

Rellena toda la pantalla (los 240×240 píxeles de la GRAM) con un color sólido. Equivale a `GC9A01_DrawFilledRectangle()` sobre el área completa.

```c
GC9A01_Status_t GC9A01_FillScreen(uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `color` | `uint16_t` | Color de relleno en formato RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawLine()` - Dibujar Línea

Dibuja una línea entre dos puntos (ambos extremos incluidos). Las líneas horizontales y verticales se delegan en las variantes rápidas (`GC9A01_DrawFastHLine()` / `GC9A01_DrawFastVLine()`); el resto usa el algoritmo de Bresenham. Las coordenadas fuera de rango se recortan automáticamente.

```c
GC9A01_Status_t GC9A01_DrawLine(int16_t x0, int16_t y0,
                                int16_t x1, int16_t y1,
                                uint16_t color);
```

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawFastVLine()` / `GC9A01_DrawFastHLine()` - Líneas Rápidas

Dibujan una línea vertical u horizontal sin pasar por el algoritmo de Bresenham: emiten una única ventana de direccionamiento y una ráfaga de datos. El alto/ancho puede pasarse como negativo; en ese caso la línea crece hacia arriba/izquierda desde el punto de partida. Las coordenadas y longitudes se recortan automáticamente.

```c
GC9A01_Status_t GC9A01_DrawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color);
GC9A01_Status_t GC9A01_DrawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x`, `y` | `int16_t` | Punto de inicio de la línea |
| `h` | `int16_t` | Alto de la línea, en `DrawFastVLine` (negativo = hacia arriba) |
| `w` | `int16_t` | Ancho de la línea, en `DrawFastHLine` (negativo = hacia la izquierda) |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK` (incluido el caso `h`/`w == 0`, que no dibuja nada), `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawRectangle()` - Dibujar Rectángulo

Dibuja el contorno de un rectángulo definido por su esquina superior izquierda `(x, y)` y su tamaño `(w, h)`.

```c
GC9A01_Status_t GC9A01_DrawRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
```

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_WriteFilledRectangle()` / `GC9A01_DrawFilledRectangle()` - Rectángulo Relleno

Rellena un rectángulo con un color sólido. Acepta `w`/`h` negativos (se normalizan moviendo la esquina) y descarta los rectángulos completamente fuera de pantalla. `GC9A01_DrawFilledRectangle()` es un alias de `GC9A01_WriteFilledRectangle()`.

```c
GC9A01_Status_t GC9A01_WriteFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x`, `y` | `int16_t` | Esquina superior izquierda del rectángulo |
| `w` | `int16_t` | Ancho del rectángulo (negativo = hacia la izquierda de la esquina) |
| `h` | `int16_t` | Alto del rectángulo (negativo = hacia arriba de la esquina) |
| `color` | `uint16_t` | Color de relleno en formato RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawTriangle()` / `GC9A01_DrawFilledTriangle()` - Triángulos

`GC9A01_DrawTriangle()` traza las tres aristas del triángulo delegando en `GC9A01_DrawLine()`. `GC9A01_DrawFilledTriangle()` lo rellena con un barrido de líneas horizontales: los vértices se ordenan por coordenada Y y los bordes se interpolan con aritmética entera. Los triángulos degenerados (los tres vértices en la misma fila) se reducen a un tramo horizontal.

```c
GC9A01_Status_t GC9A01_DrawTriangle(int16_t x0, int16_t y0,
                                    int16_t x1, int16_t y1,
                                    int16_t x2, int16_t y2,
                                    uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledTriangle(int16_t x0, int16_t y0,
                                          int16_t x1, int16_t y1,
                                          int16_t x2, int16_t y2,
                                          uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x0`, `y0` | `int16_t` | Primer vértice |
| `x1`, `y1` | `int16_t` | Segundo vértice |
| `x2`, `y2` | `int16_t` | Tercer vértice |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawEllipse()` / `GC9A01_DrawFilledEllipse()` - Elipses

`GC9A01_DrawEllipse()` traza el contorno de una elipse con el algoritmo de punto medio de Zingl (variante entera, la misma que `ILI9341_DrawEllipse()`), recortando cada píxel a los límites de la pantalla. `GC9A01_DrawFilledEllipse()` rellena cada fila visitada con un tramo horizontal completo, lo que reduce el coste a 2 × `ry` + 1 transacciones SPI.

Los casos degenerados (`rx == 0` o `ry == 0`) se dibujan como una línea vertical u horizontal. El término de error se calcula en 64 bits, por lo que no desborda con semiejes grandes.

```c
GC9A01_Status_t GC9A01_DrawEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x0`, `y0` | `int16_t` | Centro de la elipse |
| `rx` | `int16_t` | Semieje horizontal en píxeles (no negativo) |
| `ry` | `int16_t` | Semieje vertical en píxeles (no negativo) |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_INVALID_PARAM` si `rx` o `ry` son negativos, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawCircle()` / `GC9A01_DrawFilledCircle()` - Círculos

Caso particular de las elipses con `rx == ry == r`: heredan su recorte, su validación y su aritmética en 64 bits. `GC9A01_DrawFilledCircle()` cuesta 2 × `r` + 1 transacciones SPI. Con `r == 0` se dibuja un único píxel.

```c
GC9A01_Status_t GC9A01_DrawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x0`, `y0` | `int16_t` | Centro del círculo |
| `r` | `int16_t` | Radio en píxeles (no negativo) |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_INVALID_PARAM` si `r` es negativo, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawArc()` / `GC9A01_DrawFilledArc()` - Arcos

`GC9A01_DrawArc()` traza las cuatro aristas que delimitan un sector de anillo: la curva exterior de radio `r1`, la interior de radio `r2` y las dos rectas radiales que unen ambas en los ángulos `start` y `end`. `GC9A01_DrawFilledArc()` rellena ese mismo sector. Son la primitiva natural para indicadores circulares (gauges, anillos de progreso) en este panel.

```c
GC9A01_Status_t GC9A01_DrawArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x0`, `y0` | `int16_t` | Centro del arco |
| `r1` | `int16_t` | Radio exterior (si se pasa menor que `r2`, se intercambian) |
| `r2` | `int16_t` | Radio interior (un radio de `0` se eleva a `1`) |
| `start` | `float` | Ángulo inicial en grados (0° = derecha, sentido horario) |
| `end` | `float` | Ángulo final en grados |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_INVALID_PARAM` si `r1` o `r2` son negativos, `GC9A01_ERROR` si falla la transmisión SPI.

> [!NOTE]
> Los ángulos van en grados, con **0° en la derecha** y creciendo en sentido **horario** (hacia abajo). Si `end < start` el barrido pasa por 0° (por ejemplo, `350° → 10°` son 20°). Si `start` y `end` coinciden tras normalizar pero los valores originales no (caso `0° → 360°`), se dibuja el anillo completo. Si `start == end` el sector degenera y solo se traza la arista radial.

> [!TIP]
> Son el equivalente de `ILI9341_DrawArc()` / `ILI9341_DrawFilledArc()` de la librería `ILI9341_Disc1`, con la misma convención de ángulos, pero con la geometría corregida: el algoritmo heredado no dibuja los barridos de más de 180° ni el arco completo.

---

#### `GC9A01_DrawRoundRect()` / `GC9A01_DrawFilledRoundRect()` - Rectángulos Redondeados

`GC9A01_DrawRoundRect()` dibuja el contorno de un rectángulo combinando los lados rectos con cuatro cuadrantes de círculo en las esquinas. `GC9A01_DrawFilledRoundRect()` lo rellena combinando un rectángulo central con los cuadrantes de círculo relleno. El radio se recorta automáticamente a la mitad del lado menor.

```c
GC9A01_Status_t GC9A01_DrawRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);
GC9A01_Status_t GC9A01_DrawFilledRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x0`, `y0` | `int16_t` | Esquina superior izquierda |
| `w`, `h` | `int16_t` | Ancho y alto del rectángulo |
| `radius` | `int16_t` | Radio de las esquinas en píxeles |
| `color` | `uint16_t` | Color RGB565 |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_DrawBitmap()` - Dibujar Bitmap

Dibuja un bitmap monocromo de 1 bit por píxel residente en memoria, usando el color indicado para los bits activos y descartando los bits inactivos (transparentes). Cada fila del bitmap se rellena a byte completo y los bits se leen de MSB a LSB.

```c
GC9A01_Status_t GC9A01_DrawBitmap(int16_t x, int16_t y, const uint8_t bitmap[], int16_t w, int16_t h, uint16_t color);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x`, `y` | `int16_t` | Esquina superior izquierda del bitmap |
| `bitmap` | `const uint8_t[]` | Bitmap monocromo (MSB primero, filas rellenadas a byte completo) |
| `w`, `h` | `int16_t` | Ancho y alto del bitmap en píxeles |
| `color` | `uint16_t` | Color RGB565 de los bits activos |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_ERROR` si falla la transmisión SPI.

---

#### `GC9A01_Putc()` - Renderizar Carácter

Renderiza un carácter ASCII imprimible (32..126) a partir de una definición de fuente `LCD_FontDef_t`. Abre una ventana del tamaño de la celda y vuelca el glifo fila a fila dentro de una única transacción `RAMWR` (CS bajo), en lugar de un píxel por píxel.

```c
GC9A01_Status_t GC9A01_Putc(uint16_t x, uint16_t y, char c,
                            LCD_FontDef_t* font,
                            uint16_t foreground, uint16_t background);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x`, `y` | `uint16_t` | Esquina superior izquierda de la celda |
| `c` | `char` | Carácter ASCII a renderizar (rango `' '` – `'~'`) |
| `font` | `LCD_FontDef_t*` | Puntero a la definición de la fuente (`lcd_fonts.h`) |
| `foreground` | `uint16_t` | Color de los píxeles activos (RGB565) |
| `background` | `uint16_t` | Color del fondo de la celda (RGB565) |

**Retorna**: `GC9A01_OK` (los caracteres fuera de 32..126 se ignoran y devuelven `GC9A01_OK`), `GC9A01_NOT_INITIALIZED`, `GC9A01_INVALID_PARAM` si `font` es NULL, tiene un ancho mayor de 16 px o la celda no cabe en la pantalla, `GC9A01_ERROR` si falla la transmisión SPI.

> [!NOTE]
> Si la celda no cabe en el ancho restante, la función salta al inicio de la línea siguiente (`x = 0`, `y += FontHeight`). Tras el dibujo, el cursor de texto interno avanza `FontWidth` columnas.

---

#### `GC9A01_Puts()` - Renderizar Cadena

Renderiza una cadena terminada en nulo. Interpreta `'\n'` como salto de línea retornando a la posición `x` inicial con la que se llamó a `Puts()`. La secuencia `'\n'`+`'\r'` avanza a la siguiente línea y reinicia la columna a 0. Un `'\r'` aislado es ignorado.

```c
GC9A01_Status_t GC9A01_Puts(uint16_t x, uint16_t y, const char* str,
                            LCD_FontDef_t* font,
                            uint16_t foreground, uint16_t background);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `x`, `y` | `uint16_t` | Esquina superior izquierda del primer carácter |
| `str` | `const char*` | Cadena terminada en nulo |
| `font` | `LCD_FontDef_t*` | Puntero a la definición de la fuente (`lcd_fonts.h`) |
| `foreground` | `uint16_t` | Color del texto (RGB565) |
| `background` | `uint16_t` | Color de fondo de las celdas (RGB565) |

**Retorna**: `GC9A01_OK`, `GC9A01_NOT_INITIALIZED`, `GC9A01_INVALID_PARAM` si `str` o `font` son NULL, `GC9A01_ERROR` si falla la transmisión SPI (se detiene en el primer carácter que falle).

---

#### `GC9A01_GetStringSize()` - Tamaño de Cadena

Calcula el tamaño en píxeles que ocupará una cadena al renderizarla en una sola línea con la fuente indicada: el ancho es `FontWidth` × número de caracteres y el alto es `FontHeight`. No tiene en cuenta los `'\n'`.

```c
void GC9A01_GetStringSize(const char* str, LCD_FontDef_t* font, uint16_t* width, uint16_t* height);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `str` | `const char*` | Cadena terminada en nulo |
| `font` | `LCD_FontDef_t*` | Definición de la fuente |
| `width` | `uint16_t*` | Ancho total en píxeles (salida) |
| `height` | `uint16_t*` | Alto total en píxeles (salida) = `font->FontHeight` |

> [!NOTE]
> Si algún puntero es `NULL` la función retorna sin escribir en `width` ni `height`: inicializa las variables de salida si no puedes garantizar los punteros. No requiere que el driver esté inicializado.

---

## Colores Predefinidos

La librería incluye **147 macros de colores** en formato **RGB565**, generadas a partir de la paleta estándar de nombres de color **X11/CSS** (p. ej. `GC9A01_COLOR_CORNFLOWERBLUE`, `GC9A01_COLOR_MEDIUMSEAGREEN`, `GC9A01_COLOR_DARKSLATEGRAY`). Todas se definen internamente con la macro `RGB565()`.

```c
/* Convierte componentes R, G, B de 8 bits (0-255) a un color RGB565 de 16 bits */
#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))

/* Expande un color RGB565 de 16 bits de vuelta a RGB888 de 24 bits (con pérdida de precisión) */
#define RGB16TO24(c) ((((uint32_t)(c) & 0xF800) << 8) | (((c) & 0x07E0) << 5) | (((c) & 0x1F) << 3))
```

<details>
<summary>Ver los 147 colores predefinidos</summary>

| Macro | Valor RGB565 |
|-------|--------------|
| `GC9A01_COLOR_ALICEBLUE` | `0xF7DF` |
| `GC9A01_COLOR_ANTIQUEWHITE` | `0xFF7B` |
| `GC9A01_COLOR_AQUA` | `0x07FF` |
| `GC9A01_COLOR_AQUAMARINE` | `0x87FB` |
| `GC9A01_COLOR_AZURE` | `0xF7FF` |
| `GC9A01_COLOR_BEIGE` | `0xFFBC` |
| `GC9A01_COLOR_BISQUE` | `0xFF39` |
| `GC9A01_COLOR_BLACK` | `0x0000` |
| `GC9A01_COLOR_BLANCHEDALMOND` | `0xFF7A` |
| `GC9A01_COLOR_BLUE` | `0x001F` |
| `GC9A01_COLOR_BLUEVIOLET` | `0x897C` |
| `GC9A01_COLOR_BROWN` | `0xA965` |
| `GC9A01_COLOR_BURLYWOOD` | `0xE5D1` |
| `GC9A01_COLOR_CADETBLUE` | `0x6514` |
| `GC9A01_COLOR_CHARTREUSE` | `0x87E0` |
| `GC9A01_COLOR_CHOCOLATE` | `0xD344` |
| `GC9A01_COLOR_CORAL` | `0xFC0A` |
| `GC9A01_COLOR_CORNFLOWERBLUE` | `0x6CBE` |
| `GC9A01_COLOR_CORNSILK` | `0xFFDC` |
| `GC9A01_COLOR_CRIMSON` | `0xE0A8` |
| `GC9A01_COLOR_CYAN` | `0x07FF` |
| `GC9A01_COLOR_DARKBLUE` | `0x0011` |
| `GC9A01_COLOR_DARKCYAN` | `0x0471` |
| `GC9A01_COLOR_DARKGOLDENROD` | `0xBC41` |
| `GC9A01_COLOR_DARKGRAY` | `0xAD55` |
| `GC9A01_COLOR_DARKGREEN` | `0x0320` |
| `GC9A01_COLOR_DARKGREY` | `0xAD55` |
| `GC9A01_COLOR_DARKKHAKI` | `0xC5CD` |
| `GC9A01_COLOR_DARKMAGENTA` | `0x8811` |
| `GC9A01_COLOR_DARKOLIVEGREEN` | `0x5B66` |
| `GC9A01_COLOR_DARKORANGE` | `0xFC60` |
| `GC9A01_COLOR_DARKORCHID` | `0x99BA` |
| `GC9A01_COLOR_DARKRED` | `0x8800` |
| `GC9A01_COLOR_DARKSALMON` | `0xECCF` |
| `GC9A01_COLOR_DARKSEAGREEN` | `0x95F2` |
| `GC9A01_COLOR_DARKSLATEBLUE` | `0x49F1` |
| `GC9A01_COLOR_DARKSLATEGRAY` | `0x328A` |
| `GC9A01_COLOR_DARKSLATEGREY` | `0x328A` |
| `GC9A01_COLOR_DARKTURQUOISE` | `0x069A` |
| `GC9A01_COLOR_DARKVIOLET` | `0x981A` |
| `GC9A01_COLOR_DEEPPINK` | `0xF8B2` |
| `GC9A01_COLOR_DEEPSKYBLUE` | `0x061F` |
| `GC9A01_COLOR_DIMGRAY` | `0x6B4D` |
| `GC9A01_COLOR_DIMGREY` | `0x6B4D` |
| `GC9A01_COLOR_DODGERBLUE` | `0x249F` |
| `GC9A01_COLOR_FIREBRICK` | `0xB124` |
| `GC9A01_COLOR_FLORALWHITE` | `0xFFFE` |
| `GC9A01_COLOR_FORESTGREEN` | `0x2464` |
| `GC9A01_COLOR_FUCHSIA` | `0xF81F` |
| `GC9A01_COLOR_GAINSBORO` | `0xE6FC` |
| `GC9A01_COLOR_GHOSTWHITE` | `0xFFDF` |
| `GC9A01_COLOR_GOLD` | `0xFEC0` |
| `GC9A01_COLOR_GOLDENROD` | `0xDD24` |
| `GC9A01_COLOR_GRAY` | `0x8410` |
| `GC9A01_COLOR_GREEN` | `0x0400` |
| `GC9A01_COLOR_GREENYELLOW` | `0xB7E6` |
| `GC9A01_COLOR_GREY` | `0x8410` |
| `GC9A01_COLOR_HONEYDEW` | `0xF7FE` |
| `GC9A01_COLOR_HOTPINK` | `0xFB57` |
| `GC9A01_COLOR_INDIANRED` | `0xD2EC` |
| `GC9A01_COLOR_INDIGO` | `0x4810` |
| `GC9A01_COLOR_IVORY` | `0xFFFE` |
| `GC9A01_COLOR_KHAKI` | `0xF752` |
| `GC9A01_COLOR_LAVENDER` | `0xEF5F` |
| `GC9A01_COLOR_LAVENDERBLUSH` | `0xFF9F` |
| `GC9A01_COLOR_LAWNGREEN` | `0x87E0` |
| `GC9A01_COLOR_LEMONCHIFFON` | `0xFFFA` |
| `GC9A01_COLOR_LIGHTBLUE` | `0xB6DD` |
| `GC9A01_COLOR_LIGHTCORAL` | `0xF410` |
| `GC9A01_COLOR_LIGHTCYAN` | `0xE7FF` |
| `GC9A01_COLOR_LIGHTGOLDENRODYELLOW` | `0xFFFA` |
| `GC9A01_COLOR_LIGHTGRAY` | `0xD6BA` |
| `GC9A01_COLOR_LIGHTGREEN` | `0x9792` |
| `GC9A01_COLOR_LIGHTGREY` | `0xD6BA` |
| `GC9A01_COLOR_LIGHTPINK` | `0xFDD8` |
| `GC9A01_COLOR_LIGHTSALMON` | `0xFD0F` |
| `GC9A01_COLOR_LIGHTSEAGREEN` | `0x25B5` |
| `GC9A01_COLOR_LIGHTSKYBLUE` | `0x8E9F` |
| `GC9A01_COLOR_LIGHTSLATEGRAY` | `0x7C53` |
| `GC9A01_COLOR_LIGHTSLATEGREY` | `0x7C53` |
| `GC9A01_COLOR_LIGHTSTEELBLUE` | `0xB63C` |
| `GC9A01_COLOR_LIGHTYELLOW` | `0xFFFC` |
| `GC9A01_COLOR_LIME` | `0x07E0` |
| `GC9A01_COLOR_LIMEGREEN` | `0x3666` |
| `GC9A01_COLOR_LINEN` | `0xFF9D` |
| `GC9A01_COLOR_MAGENTA` | `0xF81F` |
| `GC9A01_COLOR_MAROON` | `0x8000` |
| `GC9A01_COLOR_MEDIUMAQUAMARINE` | `0x6E75` |
| `GC9A01_COLOR_MEDIUMBLUE` | `0x001A` |
| `GC9A01_COLOR_MEDIUMORCHID` | `0xBABA` |
| `GC9A01_COLOR_MEDIUMPURPLE` | `0x939B` |
| `GC9A01_COLOR_MEDIUMSEAGREEN` | `0x45AE` |
| `GC9A01_COLOR_MEDIUMSLATEBLUE` | `0x7B5E` |
| `GC9A01_COLOR_MEDIUMSPRINGGREEN` | `0x07F3` |
| `GC9A01_COLOR_MEDIUMTURQUOISE` | `0x4E9A` |
| `GC9A01_COLOR_MEDIUMVIOLETRED` | `0xC8B1` |
| `GC9A01_COLOR_MIDNIGHTBLUE` | `0x18CE` |
| `GC9A01_COLOR_MINTCREAM` | `0xFFFF` |
| `GC9A01_COLOR_MISTYROSE` | `0xFF3C` |
| `GC9A01_COLOR_MOCCASIN` | `0xFF37` |
| `GC9A01_COLOR_NAVAJOWHITE` | `0xFF16` |
| `GC9A01_COLOR_NAVY` | `0x0010` |
| `GC9A01_COLOR_OLDLACE` | `0xFFBD` |
| `GC9A01_COLOR_OLIVE` | `0x8400` |
| `GC9A01_COLOR_OLIVEDRAB` | `0x6C84` |
| `GC9A01_COLOR_ORANGE` | `0xFD20` |
| `GC9A01_COLOR_ORANGERED` | `0xFA20` |
| `GC9A01_COLOR_ORCHID` | `0xDB9B` |
| `GC9A01_COLOR_PALEGOLDENROD` | `0xF755` |
| `GC9A01_COLOR_PALEGREEN` | `0x9FF3` |
| `GC9A01_COLOR_PALETURQUOISE` | `0xB79E` |
| `GC9A01_COLOR_PALEVIOLETRED` | `0xDB92` |
| `GC9A01_COLOR_PAPAYAWHIP` | `0xFF9B` |
| `GC9A01_COLOR_PEACHPUFF` | `0xFEF7` |
| `GC9A01_COLOR_PERU` | `0xD428` |
| `GC9A01_COLOR_PINK` | `0xFE19` |
| `GC9A01_COLOR_PLUM` | `0xE51C` |
| `GC9A01_COLOR_POWDERBLUE` | `0xB71D` |
| `GC9A01_COLOR_PURPLE` | `0x8010` |
| `GC9A01_COLOR_RED` | `0xF800` |
| `GC9A01_COLOR_ROSYBROWN` | `0xC492` |
| `GC9A01_COLOR_ROYALBLUE` | `0x435C` |
| `GC9A01_COLOR_SADDLEBROWN` | `0x8A22` |
| `GC9A01_COLOR_SALMON` | `0xFC0E` |
| `GC9A01_COLOR_SANDYBROWN` | `0xFD2C` |
| `GC9A01_COLOR_SEAGREEN` | `0x346B` |
| `GC9A01_COLOR_SEASHELL` | `0xFFBE` |
| `GC9A01_COLOR_SIENNA` | `0xA2A6` |
| `GC9A01_COLOR_SILVER` | `0xC618` |
| `GC9A01_COLOR_SKYBLUE` | `0x8E9D` |
| `GC9A01_COLOR_SLATEBLUE` | `0x6AFA` |
| `GC9A01_COLOR_SLATEGRAY` | `0x7412` |
| `GC9A01_COLOR_SLATEGREY` | `0x7412` |
| `GC9A01_COLOR_SNOW` | `0xFFFF` |
| `GC9A01_COLOR_SPRINGGREEN` | `0x07F0` |
| `GC9A01_COLOR_STEELBLUE` | `0x4C37` |
| `GC9A01_COLOR_TAN` | `0xD5B2` |
| `GC9A01_COLOR_TEAL` | `0x0410` |
| `GC9A01_COLOR_THISTLE` | `0xDE1B` |
| `GC9A01_COLOR_TOMATO` | `0xFB29` |
| `GC9A01_COLOR_TURQUOISE` | `0x471A` |
| `GC9A01_COLOR_VIOLET` | `0xF43E` |
| `GC9A01_COLOR_WHEAT` | `0xFF16` |
| `GC9A01_COLOR_WHITE` | `0xFFFF` |
| `GC9A01_COLOR_WHITESMOKE` | `0xFFBF` |
| `GC9A01_COLOR_YELLOW` | `0xFFE0` |
| `GC9A01_COLOR_YELLOWGREEN` | `0x9E66` |

</details>

---

## Licencia

Este proyecto está bajo la licencia MIT. Consulta el archivo [LICENSE](../../LICENSE.md) para más detalles.

---

## Changelog

Todos los cambios notables de esta librería se documentan en esta sección.
El formato está basado en [Keep a Changelog](https://keepachangelog.com/es-ES/1.1.0/).

---

### [1.0.0] - 14-12-2026

Primera versión: traducción a STM32 HAL de `Arduino_GC9A01` (Arduino_GFX) para los módulos redondos de 1.28" y 240×240.

#### Added
- **Inicialización y control**: `GC9A01_Init()` con validación de la configuración SPI (8 bits, MSB first, modo 0 o 3), reset por hardware y secuencia de `gc9a01_init_operations`; `GC9A01_DeInit()`, `GC9A01_Rotate()` (cuatro orientaciones, BGR siempre activo), `GC9A01_InvertDisplay()` con polaridad IPS configurable (`GC9A01_IPS`), `GC9A01_DisplayOn()` / `GC9A01_DisplayOff()`.
- **Primitivas de dibujo**: píxeles, líneas (Bresenham y rápidas), rectángulos, rectángulos redondeados, triángulos, elipses (Zingl), arcos/sectores de anillo y bitmaps monocromos, en contorno y relleno, con recorte automático contra la pantalla.
- **Texto**: `GC9A01_Putc()` / `GC9A01_Puts()` con las fuentes de `lcd_fonts.h`, y `GC9A01_GetStringSize()` para calcular el tamaño de una cadena.
- **Panel redondo**: `GC9A01_IsVisible()` indica si un píxel cae dentro del círculo visible.
- **Paleta** de 147 colores X11/CSS en RGB565 y las macros `RGB565()` / `RGB16TO24()`.
