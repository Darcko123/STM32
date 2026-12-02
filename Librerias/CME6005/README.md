# Librería para el módulo receptor WWVB/60 kHz (CME6005) en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32-32-bit-arm-cortex-mcus.html)
[![Version](https://img.shields.io/badge/Version-2.0.0-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/CME6005)
[![Protocol](https://img.shields.io/badge/Protocol-WWVB%2060kHz-orange.svg)](https://www.nist.gov/pml/time-and-frequency-division/radio-stations/wwvb)

---

## Tabla de Contenidos
- [Librería para el módulo receptor WWVB/60 kHz (CME6005) en STM32](#librería-para-el-módulo-receptor-wwvb60-khz-cme6005-en-stm32)
  - [Tabla de Contenidos](#tabla-de-contenidos)
  - [Descripción](#descripción)
  - [Características](#características)
  - [Pinout y Conexiones](#pinout-y-conexiones)
  - [Configuración GPIO en CubeMX](#configuración-gpio-en-cubemx)
    - [Pin PON](#pin-pon)
    - [Pin NTCO](#pin-ntco)
  - [Instalación](#instalación)
  - [Uso Básico](#uso-básico)
    - [1. Inicialización](#1-inicialización)
    - [2. Configurar interrupciones GPIO](#2-configurar-interrupciones-gpio)
    - [3. Leer la hora](#3-leer-la-hora)
    - [4. Ciclo de bajo consumo](#4-ciclo-de-bajo-consumo)
  - [API Reference](#api-reference)
    - [Tipos de Datos](#tipos-de-datos)
      - [`CME6005_Status_t` — Códigos de retorno](#cme6005_status_t--códigos-de-retorno)
      - [`CME6005_Tiempo_t` — Tiempo decodificado](#cme6005_tiempo_t--tiempo-decodificado)
    - [Parámetros configurables](#parámetros-configurables)
    - [Funciones Públicas](#funciones-públicas)
      - [`CME6005_Init()` / `CME6005_DeInit()` — Inicialización](#cme6005_init--cme6005_deinit--inicialización)
      - [`CME6005_PowerOn()` / `CME6005_PowerDown()` — Control de energía](#cme6005_poweron--cme6005_powerdown--control-de-energía)
      - [`CME6005_Reset()` — Reinicio de sincronización](#cme6005_reset--reinicio-de-sincronización)
      - [`CME6005_NTCO_RisingEdgeCallback()` / `CME6005_NTCO_FallingEdgeCallback()`](#cme6005_ntco_risingedgecallback--cme6005_ntco_fallingedgecallback)
      - [`CME6005_IsFrameReady()` — Consulta de trama](#cme6005_isframeready--consulta-de-trama)
      - [`CME6005_GetTime()` — Obtener tiempo decodificado](#cme6005_gettime--obtener-tiempo-decodificado)
  - [Protocolo WWVB](#protocolo-wwvb)
    - [Modulación](#modulación)
    - [Estructura de la trama](#estructura-de-la-trama)
    - [Sincronización](#sincronización)
  - [Licencia](#licencia)
  - [Changelog](#changelog)
    - [\[2.0.0\] - 02-12-2026](#200---02-12-2026)
    - [\[1.0.0\] - 20-04-2026](#100---20-04-2026)

---

## Descripción

Librería desarrollada en C para la decodificación de la señal de tiempo atómico **WWVB** (60 kHz, NIST, Fort Collins CO) mediante el IC receptor **C-MAX CME6005**, integrado en el módulo **WVB-0860N-03A**.

La librería implementa una máquina de estados que se ejecuta en el contexto de interrupciones GPIO del STM32. A partir de las duraciones de los pulsos en la línea `NTCO`, decodifica la trama de 60 bits transmitida cada minuto y extrae: hora UTC, día del año, año, información de horario de verano (DST), año bisiesto, aviso de segundo intercalar y corrección UT1.

---

## Características

- Decodificación completa del protocolo WWVB (trama de 60 bits/minuto).
- Sincronización automática por detección de dos marcadores de 800 ms consecutivos.
- Recepción continua: una vez sincronizada, entrega una trama cada minuto sin volver a buscar sincronía.
- Validación en tiempo real de los marcadores (posiciones 0, 9, 19, 29, 39, 49 y 59) y rechazo de pulsos de ruido o de señal perdida; ante cualquier error se resincroniza sola.
- Validación de rangos (dígitos BCD, minutos, horas, día del año): las tramas con valores imposibles se descartan y se reportan con `CME6005_FRAME_ERROR`.
- Umbrales de clasificación de pulsos calibrables en tiempo de compilación.
- Control de encendido/apagado del módulo mediante el pin `PON` para aplicaciones de bajo consumo.
- API no bloqueante: la decodificación ocurre en interrupciones; el lazo principal solo consulta si la trama está lista. La lectura del tiempo se hace en sección crítica.
- Compatible con todas las familias STM32 con HAL (F0, F1, F4, L0, L4, etc.).
- Sin dependencias externas; usa únicamente `HAL_GetTick()`, `HAL_Delay()` y `HAL_GPIO_WritePin()`.

---

## Pinout y Conexiones

El módulo WVB-0860N-03A expone cuatro pines:

| Pin módulo | Dirección | Descripción | Conexión STM32 |
|------------|-----------|-------------|----------------|
| **GND**    | —         | Tierra | GND |
| **VCC**    | Entrada   | Alimentación 1.1–3.3 V | 3.3 V |
| **PON**    | Entrada   | Power ON, activo en LOW | GPIO Output (Push-Pull) |
| **NTCO**   | Salida    | Señal demodulada invertida | GPIO Input + EXTI (ambos flancos) |

> [!NOTE]
> `NTCO` corresponde al pin `TCON` del CME6005 (salida complementaria). Está en **HIGH** mientras la portadora está caída y vuelve a **LOW** cuando la portadora se restaura. *Polaridad pendiente de verificar en hardware (ver [BUGS.md](BUGS.md) #7).*
> Esta polaridad aún no se ha verificado en hardware; si los pulsos medidos rondan 800/500/200 ms invertidos (p. ej. 200 ms donde se esperan 800 ms), intercambia los callbacks de subida y bajada.

> [!WARNING]
> Alimentar el módulo con **3.3 V máximo**. El CME6005 soporta hasta 5.5 V en VCC, pero el módulo WVB-0860N-03A especifica 3.3 V como máximo operativo.

---

## Configuración GPIO en CubeMX

### Pin PON
| Parámetro | Valor |
|-----------|-------|
| Mode | GPIO Output Push-Pull |
| Pull | No pull-up/pull-down |
| Initial Output Level | High (módulo apagado al inicio) |
| Speed | Low |

### Pin NTCO
| Parámetro | Valor |
|-----------|-------|
| Mode | GPIO EXTI — Rising/Falling edge |
| Pull | Pull-down (si la salida NTCO es open-drain) |
| NVIC | Habilitar la interrupción EXTIx correspondiente |

---

## Instalación

1. Copia `CME6005.c` y `CME6005.h` a tu proyecto (ej: `Core/Src/` y `Core/Inc/`).
2. Configura `PON` y `NTCO` en CubeMX como se indica arriba y genera el código. La librería incluye `main.h`, así que toma el HAL de tu familia STM32 sin cambios.
3. Incluye la librería:
   ```c
   #include "CME6005.h"
   ```

---

## Uso Básico

Los ejemplos usan las etiquetas de CubeMX `CME_PON` y `CME_NTCO` (macros `CME_PON_GPIO_Port`, `CME_PON_Pin`, etc. en `main.h`).

### 1. Inicialización

```c
#include "CME6005.h"

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();

    // Guarda el pin PON y deja el módulo apagado (PON = HIGH)
    CME6005_Init(CME_PON_GPIO_Port, CME_PON_Pin);

    // Encender el módulo y esperar estabilización (~2 s, bloqueante)
    CME6005_PowerOn();

    while (1)
    {
        if (CME6005_IsFrameReady())
        {
            CME6005_Tiempo_t t;
            CME6005_GetTime(&t);

            // Usar t.horas, t.minutos, t.dia_del_anio, t.anio ...
        }
    }
}
```

### 2. Configurar interrupciones GPIO

El pin NTCO lo gestiona CubeMX; la librería no lo conoce. Llama a los callbacks desde `HAL_GPIO_EXTI_Callback()`:

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != CME_NTCO_Pin) { return; }

    if (HAL_GPIO_ReadPin(CME_NTCO_GPIO_Port, CME_NTCO_Pin) == GPIO_PIN_SET)
    {
        CME6005_NTCO_RisingEdgeCallback();   // Portadora cae
    }
    else
    {
        CME6005_NTCO_FallingEdgeCallback();  // Portadora se restaura
    }
}
```

> [!NOTE]
> La interrupción EXTI del STM32 debe configurarse para **ambos flancos** (Rising + Falling).
> En el callback, leer el nivel actual del pin para discriminar el flanco.

### 3. Leer la hora

```c
CME6005_Tiempo_t tiempo;

switch (CME6005_GetTime(&tiempo))
{
    case CME6005_OK:
        printf("UTC: %02d:%02d  Dia: %03d  Anio: 20%02d\r\n",
               tiempo.horas, tiempo.minutos,
               tiempo.dia_del_anio, tiempo.anio);

        if (tiempo.dst == 0x03) {
            printf("Horario de verano vigente\r\n");
        }
        break;

    case CME6005_FRAME_ERROR:
        // Trama recibida con valores fuera de rango; la recepción continúa
        break;

    default:   // CME6005_NOT_READY: aún no hay trama
        break;
}
```

### 4. Ciclo de bajo consumo

```c
// Encender solo para sincronizar una vez por hora
CME6005_PowerOn();

while (!CME6005_IsFrameReady())
{
    // Esperar; puede entrar en modo SLEEP entre interrupciones
    __WFI();
}

CME6005_Tiempo_t tiempo;
CME6005_GetTime(&tiempo);

// Apagar el módulo hasta la próxima sincronización
CME6005_PowerDown();
// Consumo en Power Down: < 0.05 µA (CME6005 datasheet)
```

---

## API Reference

### Tipos de Datos

#### `CME6005_Status_t` — Códigos de retorno

```c
typedef enum {
    CME6005_OK               = 0,  // Operación exitosa
    CME6005_ERROR            = 1,  // Error en la operación
    CME6005_TIMEOUT          = 2,  // Timeout en la operación
    CME6005_NOT_INITIALIZED  = 3,  // Módulo no inicializado
    CME6005_INVALID_PARAM    = 4,  // Parámetro inválido
    CME6005_NOT_READY        = 5,  // Trama aún no disponible
    CME6005_FRAME_ERROR      = 6   // Trama descartada (valores fuera de rango)
} CME6005_Status_t;
```

#### `CME6005_Tiempo_t` — Tiempo decodificado

```c
typedef struct {
    uint8_t  minutos;            // 0–59
    uint8_t  horas;              // 0–23 (UTC)
    uint16_t dia_del_anio;       // 1–366
    uint8_t  anio;               // 00–99 (últimos dos dígitos)
    uint8_t  dst;                // bit1 = bit 57 WWVB, bit0 = bit 58 (ver tabla)
    uint8_t  anio_bisiesto;      // 1 = año bisiesto
    uint8_t  segundo_intercalar; // 1 = leap second al final del mes
    int8_t   correccion_ut1;     // corrección UT1 en décimas de segundo
} CME6005_Tiempo_t;
```

| Campo `dst` | Significado |
|-------------|-------------|
| `0b00` (0) | Hora estándar |
| `0b11` (3) | Horario de verano vigente |
| `0b10` (2) | Horario de verano comienza hoy a las 02:00 |
| `0b01` (1) | Horario de verano termina hoy a las 02:00 |

---

### Parámetros configurables

Se pueden redefinir antes de incluir `CME6005.h` o con `-D` en el compilador, para calibrar la clasificación de pulsos según la calidad de la señal:

| Macro | Valor por defecto | Uso |
|-------|-------------------|-----|
| `CME6005_BIT0_THRESHOLD_MS` | 350 | Pulsos menores son bit "0" (nominal 200 ms) |
| `CME6005_BIT1_THRESHOLD_MS` | 650 | Pulsos menores son bit "1" (nominal 500 ms); mayores, marcador |
| `CME6005_PULSE_MIN_MS` | 100 | Pulsos más cortos se consideran ruido |
| `CME6005_PULSE_MAX_MS` | 1000 | Pulsos más largos indican señal perdida |
| `CME6005_POWER_ON_DELAY_MS` | 2000 | Espera tras `PON = LOW` (típico 0.5 s, máx 2 s) |

`CME6005_FRAME_BITS` (60) es fijo por el protocolo.

---

### Funciones Públicas

#### `CME6005_Init()` / `CME6005_DeInit()` — Inicialización

```c
CME6005_Status_t CME6005_Init(GPIO_TypeDef* pon_port, uint16_t pon_pin);
CME6005_Status_t CME6005_DeInit(void);
```

`CME6005_Init()` guarda el pin PON (ya configurado como salida por `MX_GPIO_Init()`) y deja el módulo apagado (PON = HIGH). Si ya estaba inicializado, desinicializa y vuelve a inicializar.

- **Retorno**: `CME6005_OK`, o `CME6005_INVALID_PARAM` si `pon_port` es `NULL` (el estado no se modifica).

`CME6005_DeInit()` apaga el receptor, descarta cualquier trama pendiente e ignora los flancos de NTCO hasta el siguiente `CME6005_Init()`.

- **Retorno**: `CME6005_OK`, o `CME6005_NOT_INITIALIZED`.

---

#### `CME6005_PowerOn()` / `CME6005_PowerDown()` — Control de energía

```c
CME6005_Status_t CME6005_PowerOn(void);   // PON = LOW, espera 2 s
CME6005_Status_t CME6005_PowerDown(void); // PON = HIGH
```

`CME6005_PowerOn()` bloquea `CME6005_POWER_ON_DELAY_MS` ms con `HAL_Delay()` para garantizar la estabilización interna del IC, descarta cualquier trama pendiente e inicia la sincronización. Con el receptor apagado, los flancos de NTCO se ignoran.

- **Retorno**: `CME6005_OK`, o `CME6005_NOT_INITIALIZED`.

---

#### `CME6005_Reset()` — Reinicio de sincronización

```c
CME6005_Status_t CME6005_Reset(void);
```

Descarta la trama en curso y vuelve a buscar dos marcadores consecutivos sin apagar el módulo. Una trama ya decodificada sigue disponible para `CME6005_GetTime()`.

- **Retorno**: `CME6005_OK`, o `CME6005_NOT_INITIALIZED`.

---

#### `CME6005_NTCO_RisingEdgeCallback()` / `CME6005_NTCO_FallingEdgeCallback()`

```c
void CME6005_NTCO_RisingEdgeCallback(void);
void CME6005_NTCO_FallingEdgeCallback(void);
```

Deben llamarse desde `HAL_GPIO_EXTI_Callback()`. El flanco de subida marca el inicio del segundo WWVB; el de bajada mide la duración del pulso y actualiza la máquina de estados. Se ignoran si el módulo no está inicializado o está apagado.

---

#### `CME6005_IsFrameReady()` — Consulta de trama

```c
uint8_t CME6005_IsFrameReady(void);
```

- **Retorno**: `1` si hay trama lista para `CME6005_GetTime()`; `0` si no la hay o el módulo no está inicializado.

---

#### `CME6005_GetTime()` — Obtener tiempo decodificado

```c
CME6005_Status_t CME6005_GetTime(CME6005_Tiempo_t* tiempo);
```

Copia el tiempo decodificado a `tiempo` y consume la trama (`CME6005_IsFrameReady()` vuelve a 0). La recepción continúa sin perder sincronía; la siguiente trama queda lista al terminar el minuto.

- **Retorno**:
  - `CME6005_OK`: había trama lista y se copió.
  - `CME6005_INVALID_PARAM`: `tiempo` es `NULL` (la trama no se consume).
  - `CME6005_NOT_INITIALIZED`: módulo no inicializado.
  - `CME6005_NOT_READY`: aún no hay trama decodificada.
  - `CME6005_FRAME_ERROR`: la última trama se descartó por valores fuera de rango (se reporta una sola vez; la recepción continúa).

---

## Protocolo WWVB

### Modulación

La estación WWVB (Fort Collins, CO — 40°40'N 105°03'W, 60 kHz, 50 kW) transmite en formato OOK (On-Off Keying) con reducción de amplitud de portadora de 10 dB al inicio de cada segundo:

| Duración del pulso | Significado |
|--------------------|-------------|
| **200 ms**         | Bit "0"     |
| **500 ms**         | Bit "1"     |
| **800 ms**         | Marcador de posición (P) |

### Estructura de la trama

La trama dura exactamente **60 segundos** (bits 0–59). Los campos de tiempo se codifican en BCD:

| Bits    | Pesos BCD        | Campo                      |
|---------|------------------|----------------------------|
| 0       | —                | Marcador de referencia (FRM)|
| 1–3     | 40, 20, 10       | Minutos (decenas)          |
| 5–8     | 8, 4, 2, 1       | Minutos (unidades)         |
| 9       | —                | Marcador P1                |
| 12–13   | 20, 10           | Horas (decenas)            |
| 15–18   | 8, 4, 2, 1       | Horas (unidades)           |
| 19      | —                | Marcador P2                |
| 22–23   | 200, 100         | Día del año (centenas)     |
| 25–28   | 80, 40, 20, 10   | Día del año (decenas)      |
| 29      | —                | Marcador P3                |
| 30–33   | 8, 4, 2, 1       | Día del año (unidades)     |
| 36–38   | +, −, +          | Signo UT1                  |
| 39      | —                | Marcador P4                |
| 40–43   | 0.8, 0.4, 0.2, 0.1 | Corrección UT1           |
| 45–48   | 80, 40, 20, 10   | Año (decenas)              |
| 49      | —                | Marcador P5                |
| 50–53   | 8, 4, 2, 1       | Año (unidades)             |
| 55      | —                | Indicador año bisiesto     |
| 56      | —                | Advertencia seg. intercalar|
| 57–58   | —                | Bits DST                   |
| 59      | —                | Marcador P0                |

### Sincronización

La librería busca **dos pulsos de 800 ms consecutivos** para sincronizarse:
- **Segundo 59**: Marcador P0 — fin de la trama anterior.
- **Segundo 0**: Marcador de referencia de trama (FRM) — inicio de la nueva trama.

Una vez sincronizada, valida en tiempo real que haya marcadores exactamente en los bits 0, 9, 19, 29, 39, 49 y 59, y datos en el resto. Si alguno falla, o llega un pulso fuera de `[CME6005_PULSE_MIN_MS, CME6005_PULSE_MAX_MS]`, se fuerza una nueva sincronización automáticamente.

> [!NOTE]
> La sincronización inicial puede tomar entre 1 y 2 minutos dependiendo del momento en que se encienda el módulo. La recepción se ve afectada por ruido eléctrico e interferencias de RF; alejarse de fuentes de ruido (motores, pantallas, fuentes conmutadas) mejora notablemente la calidad de la señal.

---

## Licencia

Este proyecto está bajo la licencia MIT. Consulta el archivo [LICENSE](/LICENSE.md) para más detalles.

---

## Changelog

### [2.0.0] - 02-12-2026

Corrige la decodificación de la trama WWVB, habilita la recepción continua y adapta la API a las convenciones del repo, con **cambios incompatibles** en `CME6005_Init()`, los nombres de tipos y macros y los valores de `CME6005_Status_t`.

#### Added
- **Desinicialización**: `CME6005_DeInit()` apaga el receptor, descarta tramas pendientes e ignora NTCO hasta el siguiente `CME6005_Init()`.
- **Detección de tramas inválidas**: `CME6005_GetTime()` devuelve `CME6005_FRAME_ERROR` (una sola vez) cuando la última trama traía dígitos BCD, minutos, horas o día del año fuera de rango.
- **Filtro de pulsos**: `CME6005_PULSE_MIN_MS` (100 ms) y `CME6005_PULSE_MAX_MS` (1000 ms) descartan ruido y pérdida de señal y fuerzan resincronización.
- **Umbrales calibrables**: los umbrales de pulso y `CME6005_POWER_ON_DELAY_MS` se pueden redefinir en compilación (`#ifndef`).
- Códigos `CME6005_TIMEOUT` y `CME6005_INVALID_PARAM`; `CME6005_GetTime(NULL)` devuelve `CME6005_INVALID_PARAM` sin consumir la trama.

#### Changed
- **[BREAKING]** `CME6005_Init()` ya no recibe el pin NTCO (lo gestiona CubeMX como EXTI):
  `CME6005_Init(pon_port, pon_pin, ntco_port, ntco_pin)` → `CME6005_Init(pon_port, pon_pin)`.
- **[BREAKING]** `WWVB_Tiempo_t` → `CME6005_Tiempo_t`; `CME6005_GetTime(WWVB_Tiempo_t* tiempo_out)` → `CME6005_GetTime(CME6005_Tiempo_t* tiempo)`.
- **[BREAKING]** Macros renombradas con prefijo `CME6005_`: `WWVB_FRAME_BITS` → `CME6005_FRAME_BITS`, `WWVB_BIT0_THRESHOLD_MS` → `CME6005_BIT0_THRESHOLD_MS`, `WWVB_BIT1_THRESHOLD_MS` → `CME6005_BIT1_THRESHOLD_MS`.
- **[BREAKING]** Valores de `CME6005_Status_t` renumerados: `NOT_INITIALIZED` 4 → 3, `NOT_READY` 2 → 5, `FRAME_ERROR` 3 → 6. Quien compare contra los nombres no tiene que cambiar nada; quien compare contra números, sí.
- **[BREAKING]** Campo `correccion_uti` → `correccion_ut1` en `CME6005_Tiempo_t` (errata: es la corrección UT1).
- **[BREAKING]** `WWVB_State_t` deja de ser público (era un detalle interno de la máquina de estados).
- **Recepción continua**: tras completar una trama el decodificador sigue en recepción; `CME6005_GetTime()` solo consume la trama y la siguiente llega al minuto, en lugar de perder sincronía.
- `CME6005.h` incluye `main.h` en lugar de un HAL fijo (`stm32f4xx_hal.h`), así funciona en cualquier familia sin editarlo.
- `CME6005_GetTime()` lee el tiempo en sección crítica (guardando `PRIMASK`) y las variables compartidas con la ISR son `volatile`.

#### Fixed
- Los bits 55–58 se leían desplazados una posición: año bisiesto, segundo intercalar y DST salían mal.
- Solo se decodificaba, como mucho, una trama de cada dos.
- Un pulso de marcador en una posición de datos se aceptaba como bit con valor 2 y corrompía los valores BCD; ahora fuerza resincronización.
- README: la API documentada (con `CME6005_Handle_t`) no correspondía al código; marcadores FRM/P0 intercambiados en la tabla de la trama.

---

### [1.0.0] - 20-04-2026

#### Added
- Versión inicial del driver CME6005/WWVB para STM32 con HAL.
- Máquina de estados para sincronización y decodificación de tramas WWVB.
- Control de energía mediante el pin PON (Power Down / Power On).
- Decodificación completa: hora UTC, día del año, año, DST, año bisiesto, segundo intercalar y corrección UTI.
- Validación de marcadores de posición en tiempo real.
- API no bloqueante basada en callbacks de interrupción GPIO.
