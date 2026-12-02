# Librería para el módulo W25Q en STM32

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![STM32](https://img.shields.io/badge/Platform-STM32F411-black)](https://www.st.com/en/microcontrollers-microprocessors/stm32f4-series.html)
[![Version](https://img.shields.io/badge/Version-1.0.0-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/W25Q)
[![Protocol](https://img.shields.io/badge/Protocol-SPI-green.svg)](https://github.com/Darcko123/STM32/tree/main/Librerias/W25Q)

---

## Tabla de Contenidos
- [Librería para el módulo W25Q en STM32](#librería-para-el-módulo-w25q-en-stm32)
  - [Tabla de Contenidos](#tabla-de-contenidos)
  - [Descripción](#descripción)
    - [Características](#características)
    - [Modelos soportados](#modelos-soportados)
  - [Pinout y Conexiones](#pinout-y-conexiones)
    - [Bus SPI](#bus-spi)
    - [GPIO de Control](#gpio-de-control)
  - [Configuración SPI](#configuración-spi)
  - [Instalación](#instalación)
  - [Uso Básico](#uso-básico)
    - [1. Inicialización y detección del chip](#1-inicialización-y-detección-del-chip)
    - [2. Escritura y lectura en cualquier dirección](#2-escritura-y-lectura-en-cualquier-dirección)
    - [3. Escritura rápida sobre zona borrada (logs)](#3-escritura-rápida-sobre-zona-borrada-logs)
    - [4. Borrado](#4-borrado)
    - [5. Bajo consumo](#5-bajo-consumo)
  - [API Reference](#api-reference)
    - [1. Tipos de Datos](#1-tipos-de-datos)
      - [`W25Q_Status_t` - Estados de Retorno](#w25q_status_t---estados-de-retorno)
      - [`W25Q_Type_t` - Modelo de Chip](#w25q_type_t---modelo-de-chip)
      - [`W25Q_AddressMode_t` - Modo de Direccionamiento](#w25q_addressmode_t---modo-de-direccionamiento)
      - [`W25Q_Info_t` - Información del Chip](#w25q_info_t---información-del-chip)
      - [Constantes y timeouts configurables](#constantes-y-timeouts-configurables)
    - [2. Funciones Públicas](#2-funciones-públicas)
      - [`W25Q_Init()` - Inicialización del Driver](#w25q_init---inicialización-del-driver)
      - [`W25Q_DeInit()` - Desinicialización](#w25q_deinit---desinicialización)
      - [`W25Q_GetInfo()` - Información del Chip Detectado](#w25q_getinfo---información-del-chip-detectado)
      - [`W25Q_Read()` - Lectura](#w25q_read---lectura)
      - [`W25Q_Write()` - Escritura con Borrado Automático](#w25q_write---escritura-con-borrado-automático)
      - [`W25Q_WriteNoErase()` - Escritura sin Borrado](#w25q_writenoerase---escritura-sin-borrado)
      - [`W25Q_EraseSector4K()` - Borrado de Sector](#w25q_erasesector4k---borrado-de-sector)
      - [`W25Q_EraseChip()` - Borrado de Chip Completo](#w25q_erasechip---borrado-de-chip-completo)
  - [Licencia](#licencia)
  - [Changelog](#changelog)
    - [\[1.0.0\] - 30-11-2026](#100---30-11-2026)
      - [Added](#added)

## Descripción
Librería desarrollada en C para memorias Flash SPI NOR de la familia **Winbond W25Qxx** (W25Q10 … W25Q02) en microcontroladores STM32 con HAL. Ofrece lectura, escritura en cualquier dirección con gestión automática del borrado, escritura directa sobre zonas ya borradas y borrado de sector o de chip completo. El modelo se detecta automáticamente por JEDEC ID, y en los chips de 256 Mb o más se activa el direccionamiento de 4 bytes.

Es una adaptación del driver de referencia [LibDriver w25qxx](https://github.com/libdriver/w25qxx) (Shifeng Li, MIT) al estilo de librería STM32/HAL de este repositorio. Los modos Dual/Quad SPI y QSPI se omiten a propósito: no son alcanzables con el periférico SPI de la HAL (requieren QUADSPI/OCTOSPI).

---

### Características
- **Detección automática del chip**: `W25Q_Init()` lee el JEDEC ID (0x9F) y obtiene modelo, capacidad, número de sectores y de páginas. Se aceptan chips compatibles de otros fabricantes (PUYA, GigaDevice…) cuyo código de capacidad siga la tabla de Winbond; el fabricante real queda en `W25Q_Info_t::manufacturer_id`.
- **Direccionamiento de 4 bytes automático**: en modelos ≥ W25Q256 envía 0xB7 y lo confirma leyendo el bit ADS del Status Register 3, para no acceder silenciosamente a otra dirección si el chip no lo aceptó.
- **Arranque desde cualquier estado**: `W25Q_Init()` despierta la memoria de Deep Power-Down (0xAB) y hace un reset por software (0x66 + 0x99), así que funciona aunque el MCU se haya reiniciado a mitad de una operación.
- **Escritura en cualquier dirección** (`W25Q_Write`): ciclo lectura-modificación-borrado-escritura por sector, sin que el llamante tenga que alinear ni borrar. Si el tramo destino ya está en 0xFF, programa directamente y se ahorra el borrado (menos desgaste).
- **Escritura rápida sin borrado** (`W25Q_WriteNoErase`): trocea en páginas de 256 bytes y programa sin leer el sector. Pensada para logs, buffers circulares o cargas por bloques sobre zonas ya borradas.
- **Lecturas de cualquier longitud**: cruzan límites de página y sector; las transferencias largas se trocean en bloques de 1 KB dentro de la misma activación de /CS (límite de 16 bits de `HAL_SPI_Receive()`).
- **Borrado** de sector de 4 KB (`W25Q_EraseSector4K`) y de chip completo (`W25Q_EraseChip`).
- **Bajo consumo**: `W25Q_DeInit()` deja la memoria en Deep Power-Down (0xB9).
- **Validación de rangos**: punteros NULL, longitudes y direcciones fuera de la capacidad detectada devuelven `W25Q_INVALID_PARAM`, sin desbordar `addr + len`.
- **Espera de BUSY antes de cada comando**: si una operación anterior venció su timeout, el chip seguiría ocupado e ignoraría el comando siguiente; el driver lo espera para no devolver `W25Q_OK` sin haber escrito.
- **Timeouts configurables** por `#define` antes de incluir el `.h` (reset, programación de página, borrado de sector y de chip).
- **Portabilidad**: `#include "main.h"` toma automáticamente el encabezado HAL de tu familia STM32 generado por CubeMX.

> [!NOTE]
> El driver reserva **4 KB de RAM estática** (`W25Q_SectorBuffer`) para el ciclo lectura-modificación-escritura de `W25Q_Write()`.

### Modelos soportados

| Modelo | Capacidad | Código JEDEC (capacidad) | Direccionamiento |
|--------|-----------|--------------------------|------------------|
| W25Q10  | 1 Mb (128 KB)  | 0x11 | 3 bytes |
| W25Q20  | 2 Mb (256 KB)  | 0x12 | 3 bytes |
| W25Q40  | 4 Mb (512 KB)  | 0x13 | 3 bytes |
| W25Q80  | 8 Mb (1 MB)    | 0x14 | 3 bytes |
| W25Q16  | 16 Mb (2 MB)   | 0x15 | 3 bytes |
| W25Q32  | 32 Mb (4 MB)   | 0x16 | 3 bytes |
| W25Q64  | 64 Mb (8 MB)   | 0x17 | 3 bytes |
| W25Q128 | 128 Mb (16 MB) | 0x18 | 3 bytes |
| W25Q256 | 256 Mb (32 MB) | 0x19 | 4 bytes |
| W25Q512 | 512 Mb (64 MB) | 0x20 | 4 bytes |
| W25Q01  | 1 Gb (128 MB)  | 0x21 | 4 bytes |
| W25Q02  | 2 Gb (256 MB)  | 0x22 | 4 bytes |

Todos comparten páginas de **256 bytes** (unidad mínima de programación) y sectores de **4 KB** (unidad mínima de borrado).

---

## Pinout y Conexiones

### Bus SPI

| Pin W25Q | Dirección | Descripción | Configuración CubeMX |
|----------|-----------|-------------|----------------------|
| **VCC**  | Alimentación | 3.3 V (consulta el rango de tu variante en su datasheet) | N/A |
| **GND**  | Tierra | — | N/A |
| **CLK**  | Output | SPI Clock | Configurado por periférico SPI |
| **DO (IO1)** | Input | SPI Data In (MISO) | Configurado por periférico SPI |
| **DI (IO0)** | Output | SPI Data Out (MOSI) | Configurado por periférico SPI |
| **/WP (IO2)** | — | Protección de escritura | No lo usa el driver: a VCC |
| **/HOLD o /RESET (IO3)** | — | Pausa / reset por hardware | No lo usa el driver: a VCC |

> [!IMPORTANT]
> El driver solo usa SPI estándar. Si el chip va suelto (sin módulo), conecta **/WP** y **/HOLD** a VCC; con /HOLD a nivel bajo la memoria ignora el bus. La mayoría de módulos ya los llevan a VCC con resistencias de pull-up.

### GPIO de Control

| Pin W25Q | Dirección | Descripción | Tipo GPIO | Nivel por defecto | GPIO Pull-up/Pull-down | Etiqueta CubeMX (ejemplo) |
|----------|-----------|-------------|-----------|-------------------|------------------------|---------------------------|
| **/CS**  | Output | Chip Select | `GPIO_Output` | HIGH | No pull-up no pull-down | `W25_CS` |

Conexión del proyecto de ejemplo (`ExamplesLibraries/W25Q_Example`, STM32F411 Black Pill):

| STM32F411 | W25Q |
|-----------|------|
| PA4 (`W25_CS`) | /CS |
| PA5 (SPI1_SCK) | CLK |
| PA6 (SPI1_MISO) | DO |
| PA7 (SPI1_MOSI) | DI |

---

## Configuración SPI
Configura tu periférico SPI en CubeMX/STM32CubeIDE:

| Parámetro | Valor | Notas |
|-----------|-------|-------|
| **Mode** | Full-Duplex Master | STM32 controla el bus |
| **Hardware NSS** | Disable | /CS por software (GPIO) |
| **Data Size** | 8 Bits | Bytes |
| **First Bit** | MSB First | Estándar |
| **Prescaler** | 8 (12.5 MBits/s en el ejemplo) | El comando de lectura 0x03 tiene una frecuencia máxima menor que el resto; consulta `fR` en el datasheet de tu chip |
| **CPOL / CPHA** | Low / 1 Edge (modo 0) | También funciona en modo 3 (High / 2 Edge) |
| **CRC** | Disabled | No usado |

---

## Instalación
1. Copia `W25Q.c` y `W25Q.h` a tu proyecto (`Librerias/W25Q/`).
2. Incluye la librería en tu `main.c` o archivo principal:
   ```c
   #include "W25Q.h"
   ```
3. Configura SPI y el GPIO de /CS en CubeMX (ver secciones anteriores).
4. Genera código y compila.

---

## Uso Básico

### 1. Inicialización y detección del chip
```c
// En main() después de HAL_Init() y MX_SPIx_Init()
W25Q_Info_t info;

if (W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin) != W25Q_OK) {
    Error_Handler();  // Chip no responde o modelo no soportado
}

W25Q_GetInfo(&info);
printf("JEDEC %02X %02X %02X - %lu bytes, %lu sectores\r\n",
       info.manufacturer_id, info.memory_type, info.capacity_code,
       info.capacity_bytes, info.sector_count);
```

### 2. Escritura y lectura en cualquier dirección
`W25Q_Write()` no exige alinear ni borrar antes: conserva el resto del sector.

```c
const uint8_t msg[] = "Hola W25Q!";
uint8_t rx[sizeof(msg)];

// Puede cruzar límites de página y de sector
if (W25Q_Write(0x0FFC, msg, sizeof(msg)) != W25Q_OK) {
    Error_Handler();
}

W25Q_Read(0x0FFC, rx, sizeof(rx));
```

> [!WARNING]
> SPI no confirma la recepción: `W25Q_OK` indica que los comandos se enviaron y la memoria terminó, no que los datos quedaran grabados. Con el chip desconectado y MISO sin pull-up se puede obtener `W25Q_OK`. Si los datos son críticos, verifica con `W25Q_Read()` tras escribir.

### 3. Escritura rápida sobre zona borrada (logs)
`W25Q_WriteNoErase()` no lee ni borra: es mucho más rápida, pero la zona debe estar en 0xFF.

```c
#define LOG_BASE  0x10000U
static uint32_t log_addr = LOG_BASE;

void Log_Reset(void)
{
    W25Q_EraseSector4K(LOG_BASE);   // Deja el sector en 0xFF
    log_addr = LOG_BASE;
}

void Log_Append(const uint8_t* rec, uint32_t len)
{
    if (W25Q_WriteNoErase(log_addr, rec, len) == W25Q_OK) {
        log_addr += len;
    }
}
```

### 4. Borrado
```c
W25Q_EraseSector4K(0x1234);   // Borra el sector 0x1000–0x1FFF (el que contiene 0x1234)
W25Q_EraseChip();             // Bloquea hasta terminar: puede tardar minutos
```

### 5. Bajo consumo
```c
W25Q_DeInit();                                   // Deep Power-Down (0xB9)
// ...
W25Q_Init(&hspi1, W25_CS_GPIO_Port, W25_CS_Pin); // La despierta (0xAB) y re-detecta
```

---

## API Reference

### 1. Tipos de Datos

#### `W25Q_Status_t` - Estados de Retorno

```c
typedef enum {
    W25Q_OK               = 0,    /**< Operación exitosa */
    W25Q_ERROR            = 1,    /**< Error en la operación */
    W25Q_TIMEOUT          = 2,    /**< Timeout en la operación */
    W25Q_NOT_INITIALIZED  = 3,    /**< Módulo no inicializado */
    W25Q_INVALID_PARAM    = 4     /**< Parámetro inválido (puntero NULL, dirección o longitud fuera de rango) */
} W25Q_Status_t;
```

| Valor | Código | Significado |
|-------|--------|-------------|
| `W25Q_OK` | 0 | Operación completada sin errores |
| `W25Q_ERROR` | 1 | Error de SPI, chip no detectado, modelo no soportado o modo de 4 bytes no confirmado |
| `W25Q_TIMEOUT` | 2 | La memoria no quedó libre (bit BUSY) dentro del plazo |
| `W25Q_NOT_INITIALIZED` | 3 | `W25Q_Init()` no se llamó o falló |
| `W25Q_INVALID_PARAM` | 4 | Puntero NULL o rango fuera de la capacidad del chip |

#### `W25Q_Type_t` - Modelo de Chip

Valor del Manufacturer/Device ID de Winbond (comando 0x90): byte alto `0xEF` y byte bajo el Device ID. **No coincide** con el byte de capacidad del JEDEC ID (p. ej. el W25Q128 tiene Device ID 0x17 y capacidad JEDEC 0x18). El byte alto es siempre `0xEF` aunque el chip sea de otro fabricante.

```c
typedef enum {
    W25Q_TYPE_W25Q10  = 0xEF10U,  W25Q_TYPE_W25Q20  = 0xEF11U,
    W25Q_TYPE_W25Q40  = 0xEF12U,  W25Q_TYPE_W25Q80  = 0xEF13U,
    W25Q_TYPE_W25Q16  = 0xEF14U,  W25Q_TYPE_W25Q32  = 0xEF15U,
    W25Q_TYPE_W25Q64  = 0xEF16U,  W25Q_TYPE_W25Q128 = 0xEF17U,
    W25Q_TYPE_W25Q256 = 0xEF18U,  W25Q_TYPE_W25Q512 = 0xEF19U,
    W25Q_TYPE_W25Q01  = 0xEF20U,  W25Q_TYPE_W25Q02  = 0xEF21U
} W25Q_Type_t;
```

#### `W25Q_AddressMode_t` - Modo de Direccionamiento

| Valor | Descripción |
|-------|-------------|
| `W25Q_ADDRESS_MODE_3_BYTE` | Direcciones de 3 bytes (hasta 16 MB) |
| `W25Q_ADDRESS_MODE_4_BYTE` | Direcciones de 4 bytes (≥ W25Q256), seleccionado automáticamente |

#### `W25Q_Info_t` - Información del Chip

```c
typedef struct {
    W25Q_Type_t        type;             /**< Modelo detectado a partir del JEDEC ID */
    uint8_t            manufacturer_id;  /**< ID de fabricante (0xEF Winbond, 0x85 PUYA...) */
    uint8_t            memory_type;      /**< Byte de tipo de memoria del JEDEC ID */
    uint8_t            capacity_code;    /**< Byte de capacidad del JEDEC ID */
    uint32_t           capacity_bytes;   /**< Capacidad total [bytes] */
    uint32_t           sector_count;     /**< Número de sectores de 4 KB */
    uint32_t           page_count;       /**< Número de páginas de 256 bytes */
    W25Q_AddressMode_t address_mode;     /**< Modo de direccionamiento activo */
} W25Q_Info_t;
```

#### Constantes y timeouts configurables

| Macro | Valor | Descripción |
|-------|-------|-------------|
| `W25Q_PAGE_SIZE` | 256 | Tamaño de página [bytes] |
| `W25Q_SECTOR_SIZE` | 4096 | Tamaño de sector [bytes] |
| `W25Q_TIMEOUT_MS` | 100 | Timeout HAL base de una transferencia SPI [ms] |
| `W25Q_RESET_TIMEOUT_MS` | 1000 | Espera a que el chip quede listo tras el reset [ms] |
| `W25Q_PAGE_PROGRAM_TIMEOUT_MS` | 3 | Programación de una página [ms] |
| `W25Q_ERASE_4K_TIMEOUT_MS` | 400 | Borrado de sector de 4 KB [ms] |
| `W25Q_ERASE_CHIP_TIMEOUT_MS` | 1 000 000 | Borrado completo del chip [ms] |

Los cuatro últimos son los máximos del datasheet y se pueden redefinir antes de incluir el `.h` si tu chip es más lento o más rápido:

```c
#define W25Q_ERASE_CHIP_TIMEOUT_MS  (200U * 1000U)
#include "W25Q.h"
```

---

### 2. Funciones Públicas

#### `W25Q_Init()` - Inicialización del Driver

Guarda los handles, despierta la memoria de Deep Power-Down, hace un reset por software, lee el JEDEC ID para identificar el modelo y selecciona el direccionamiento (4 bytes en modelos ≥ 256 Mb). Si el driver ya estaba inicializado, primero lo desinicializa. Todas las demás funciones devuelven `W25Q_NOT_INITIALIZED` hasta que esta termina con éxito.

```c
W25Q_Status_t W25Q_Init(SPI_HandleTypeDef* hspi, GPIO_TypeDef* cs_port, uint16_t cs_pin);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `hspi` | `SPI_HandleTypeDef*` | Handle del periférico SPI |
| `cs_port` | `GPIO_TypeDef*` | Puerto GPIO del pin /CS |
| `cs_pin` | `uint16_t` | Pin GPIO de /CS |

**Retorna:** `W25Q_OK` si detectó el chip; `W25Q_ERROR` si no responde, el ID no es válido o no confirma el modo de 4 bytes; `W25Q_TIMEOUT` si no queda lista a tiempo; `W25Q_INVALID_PARAM` si `hspi` o `cs_port` son NULL.

---

#### `W25Q_DeInit()` - Desinicialización

Envía Deep Power-Down (0xB9, best-effort) y borra la configuración almacenada. `W25Q_Init()` la vuelve a despertar.

```c
W25Q_Status_t W25Q_DeInit(void);
```

**Retorna:** `W25Q_OK`, o `W25Q_NOT_INITIALIZED` si el módulo no estaba inicializado.

---

#### `W25Q_GetInfo()` - Información del Chip Detectado

```c
W25Q_Status_t W25Q_GetInfo(W25Q_Info_t* info);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `info` | `W25Q_Info_t*` | Estructura destino |

**Retorna:** `W25Q_OK`, `W25Q_INVALID_PARAM` si `info` es NULL o `W25Q_NOT_INITIALIZED`.

---

#### `W25Q_Read()` - Lectura

Lee con el comando de lectura normal (0x03). Puede cruzar páginas y sectores. Con `len == 0` devuelve `W25Q_OK` sin acceder al bus.

```c
W25Q_Status_t W25Q_Read(uint32_t addr, uint8_t* data, uint32_t len);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `addr` | `uint32_t` | Dirección inicial |
| `data` | `uint8_t*` | Buffer destino |
| `len` | `uint32_t` | Bytes a leer |

**Retorna:** `W25Q_OK`, `W25Q_ERROR` (SPI), `W25Q_TIMEOUT` (memoria aún ocupada), `W25Q_INVALID_PARAM` (NULL o rango fuera de la capacidad) o `W25Q_NOT_INITIALIZED`.

---

#### `W25Q_Write()` - Escritura con Borrado Automático

Para cada sector afectado lee los 4 KB, y si el tramo destino no está en 0xFF, modifica la copia en RAM, borra el sector y lo reescribe entero; si ya está borrado, programa directamente.

```c
W25Q_Status_t W25Q_Write(uint32_t addr, const uint8_t* data, uint32_t len);
```

| Parámetro | Tipo | Descripción |
|-----------|------|-------------|
| `addr` | `uint32_t` | Dirección inicial |
| `data` | `const uint8_t*` | Datos a escribir |
| `len` | `uint32_t` | Bytes a escribir |

**Retorna:** `W25Q_OK`, `W25Q_ERROR`, `W25Q_TIMEOUT`, `W25Q_INVALID_PARAM` o `W25Q_NOT_INITIALIZED`.

> [!WARNING]
> Si devuelve un error, el contenido del rango escrito y del resto del sector afectado queda **indefinido**: el sector pudo borrarse sin llegar a reescribirse.

---

#### `W25Q_WriteNoErase()` - Escritura sin Borrado

Trocea en páginas de 256 bytes y programa sin leer ni borrar. Mucho más rápida que `W25Q_Write()`.

```c
W25Q_Status_t W25Q_WriteNoErase(uint32_t addr, const uint8_t* data, uint32_t len);
```

Mismos parámetros y retornos que `W25Q_Write()`.

> [!WARNING]
> La zona destino debe estar borrada (0xFF). Programar solo pasa bits de 1 a 0: sobre datos previos el resultado es el AND bit a bit de lo antiguo y lo nuevo, y la función **devuelve `W25Q_OK`**. Borra antes con `W25Q_EraseSector4K()` o `W25Q_EraseChip()`.

---

#### `W25Q_EraseSector4K()` - Borrado de Sector

Borra el sector de 4 KB que contiene `addr` (no hace falta alinear).

```c
W25Q_Status_t W25Q_EraseSector4K(uint32_t addr);
```

**Retorna:** `W25Q_OK`, `W25Q_ERROR`, `W25Q_TIMEOUT` (superó `W25Q_ERASE_4K_TIMEOUT_MS`), `W25Q_INVALID_PARAM` (dirección fuera de la capacidad) o `W25Q_NOT_INITIALIZED`.

---

#### `W25Q_EraseChip()` - Borrado de Chip Completo

Bloquea hasta que termina o vence `W25Q_ERASE_CHIP_TIMEOUT_MS`; según el modelo puede tardar varios minutos.

```c
W25Q_Status_t W25Q_EraseChip(void);
```

**Retorna:** `W25Q_OK`, `W25Q_ERROR`, `W25Q_TIMEOUT` o `W25Q_NOT_INITIALIZED`.

---

## Licencia
Este proyecto está bajo la licencia MIT. Consulta el archivo [LICENSE](/LICENSE.md) para más detalles.

---

## Changelog

Todos los cambios notables de esta librería se documentan en esta sección.
El formato está basado en [Keep a Changelog](https://keepachangelog.com/es-ES/1.1.0/).

### [1.0.0] - 30-11-2026

Primera versión publicada del driver para memorias Flash SPI NOR Winbond W25Qxx.

#### Added
- **Detección automática del chip**: `W25Q_Init()` despierta la memoria de Deep Power-Down, hace reset por software e identifica el modelo (W25Q10 … W25Q02) por JEDEC ID, aceptando compatibles de otros fabricantes.
- **Direccionamiento de 4 bytes** automático en modelos ≥ W25Q256, confirmado con el bit ADS del Status Register 3.
- **Información del chip**: `W25Q_GetInfo()` con fabricante, capacidad, sectores, páginas y modo de direccionamiento (`W25Q_Info_t`).
- **Lectura**: `W25Q_Read()` de cualquier longitud, troceada en bloques de 1 KB bajo una única activación de /CS.
- **Escritura con borrado automático**: `W25Q_Write()` con ciclo lectura-modificación-borrado-escritura por sector, omitiendo el borrado si el tramo ya está en 0xFF.
- **Escritura sin borrado**: `W25Q_WriteNoErase()` para logs y cargas por bloques sobre zonas ya borradas.
- **Borrado**: `W25Q_EraseSector4K()` y `W25Q_EraseChip()`.
- **Bajo consumo**: `W25Q_DeInit()` deja la memoria en Deep Power-Down.
- Validación de punteros y rangos (`W25Q_INVALID_PARAM`), espera de BUSY antes de cada comando y timeouts de operación redefinibles por `#define`.

---
