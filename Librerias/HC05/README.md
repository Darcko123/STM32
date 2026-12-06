# Librería para el módulo Bluetooth HC-05 en STM32

## Conexiones físicas

### Pines del módulo

La placa típica del HC-05 (ZS-040 y similares) expone 6 pines:

| Pin HC-05 | Conectar a | Notas |
|-----------|------------|-------|
| **VCC** | 5 V (directo o a través del interruptor de `HC_Power`) | La placa tiene regulador a 3.3 V; admite unos 3.6–6 V |
| **GND** | GND del STM32 | Masa común obligatoria |
| **TXD** | UART RX del STM32 (PA3) | Salida de 3.3 V, compatible directo |
| **RXD** | UART TX del STM32 (PA2) | Entrada de 3.3 V: con el STM32 no hace falta divisor resistivo |
| **EN / KEY** | `HC_EN` (PB12) o sin conectar | Alto al arrancar = modo AT; bajo = modo datos |
| **STATE** | Sin conectar | La librería no lo usa |

> [!NOTE]
> TX y RX van **cruzados**: el TX del STM32 va al RXD del módulo y viceversa.

> [!TIP]
> En algunas placas el pin EN no llega al KEY del módulo. Si `HC05_Init()` devuelve `HC05_TIMEOUT` aunque EN está en alto, mantén pulsado el botón de la placa mientras el módulo se enciende.

### Pin `HC_Power` (control de alimentación)

Un pin GPIO no puede alimentar el HC-05: el módulo consume decenas de mA al emparejar, y un pin del STM32 entrega como mucho ~25 mA. `HC_Power` debe controlar un **interruptor en el lado de VCC** (high-side) que se cierre con nivel alto, porque la librería usa `GPIO_PIN_SET` = encendido.

Montaje recomendado: un MOSFET de canal P conmuta los 5 V, y un NPN controla su compuerta desde el STM32:

![Esquemático del control de alimentación del HC-05](docs/hc05_power.png)

El esquemático fuente está en [docs/hc05_power.kicad_sch](docs/hc05_power.kicad_sch) (KiCad 9 o superior).

| Nivel en PB13 | Q1 (NPN) | Compuerta de Q2 | Q2 (P-MOSFET) | HC-05 |
|---------------|----------|-----------------|---------------|-------|
| Alto (`SET`) | Conduce | 0 V | Conduce | Encendido |
| Bajo (`RESET`) | Corte | 5 V (por R2) | Corte | Apagado |

- **R1 (1 kΩ)**: limita la corriente de base de Q1.
- **R2 (10 kΩ)**: mantiene Q2 apagado mientras el STM32 arranca o el pin está en alta impedancia.

> [!IMPORTANT]
> Evita conmutar el **GND** del módulo con un solo NPN o MOSFET de canal N (low-side). Con la masa abierta, el módulo puede alimentarse a medias a través de los pines TXD/RXD y no reiniciarse bien, y `HC05_Init()` necesita ese reinicio para entrar en modo AT.
>
> Con el interruptor en VCC puede pasar algo parecido, aunque en menor medida, por el TX del STM32 (en reposo está en alto). Si el módulo no entra en modo AT de forma fiable, añade una resistencia de 1 kΩ en serie entre PA2 y RXD.

Si no necesitas reiniciar el módulo desde el firmware, conecta VCC directo a 5 V y pasa `NULL, 0` como pin de alimentación (ver la sección siguiente).

## Configuración en STM32CubeMX

La librería solo necesita una UART y, de forma opcional, dos salidas GPIO para controlar el pin **EN/KEY** y la alimentación del módulo. El ejemplo de referencia ([HC05_Example](../../ExamplesLibraries/HC05_Example/)) usa una Black Pill (STM32F411CEU6) con esta configuración:

| Señal | Pin (ejemplo) | Periférico / Modo | User Label | ¿Obligatoria? |
|-------|---------------|-------------------|------------|---------------|
| UART TX → RXD del HC-05 | PA2 | `USART2_TX` | — | Sí |
| UART RX ← TXD del HC-05 | PA3 | `USART2_RX` | — | Sí |
| EN/KEY | PB12 | `GPIO_Output` | `HC_EN` | No |
| Alimentación | PB13 | `GPIO_Output` | `HC_Power` | No |

### 1. UART (Connectivity → USARTx)

| Parámetro | Valor | Notas |
|-----------|-------|-------|
| **Mode** | Asynchronous | — |
| **Hardware Flow Control (RS232)** | Disable | El HC-05 no usa RTS/CTS |
| **Baud Rate** | Cualquiera (p. ej. 115200) | `HC05_Init()` reconfigura la UART a 38400 (y 9600 si no responde), y `HC05_EnterDataMode()` al baudrate de datos |
| **Word Length** | 8 Bits | — |
| **Parity** | None | 8N1 |
| **Stop Bits** | 1 | — |
| **Data Direction** | Receive and Transmit | — |
| **Over Sampling** | 16 Samples | — |

> [!NOTE]
> La librería usa `HAL_UART_Transmit()`/`HAL_UART_Receive()` en modo bloqueante, así que **no** hace falta habilitar la interrupción global de la UART (NVIC) ni DMA.

### 2. GPIO EN/KEY (opcional)

| Parámetro | Valor |
|-----------|-------|
| **GPIO mode** | Output Push Pull |
| **GPIO output level** | Low |
| **GPIO Pull-up/Pull-down** | No pull-up and no pull-down |
| **Maximum output speed** | Low |
| **User Label** | `HC_EN` |

Con EN en alto al arrancar, el módulo entra en modo AT; con EN en bajo, en modo datos. Dejarlo en **Low** por defecto evita que el módulo arranque en modo AT sin que la librería lo pida.

### 3. GPIO de alimentación (opcional)

Misma configuración que EN/KEY, con User Label `HC_Power`. La librería lo trata como **activo en alto** (`GPIO_PIN_SET` = módulo encendido).

> [!WARNING]
> No alimentes el HC-05 directamente desde un pin GPIO. Usa el interruptor descrito en [Pin `HC_Power`](#pin-hc_power-control-de-alimentación).

Si no controlas la alimentación, pasa `NULL, 0` en esos parámetros: `HC05_Init()` espera 2 s para que reconectes VCC a mano con EN en alto. Si tampoco controlas EN, pasa `NULL, 0` también y pon el módulo en modo AT manualmente (botón del módulo o EN a 3.3 V al encenderlo).

### 4. Uso de las etiquetas

Con las User Labels anteriores, CubeMX genera en `main.h` las macros `HC_EN_Pin`, `HC_EN_GPIO_Port`, `HC_Power_Pin` y `HC_Power_GPIO_Port`:

```c
#include "HC05.h"

// En main(), después de MX_GPIO_Init() y MX_USART2_UART_Init()
if (HC05_Init(&huart2, HC_EN_GPIO_Port, HC_EN_Pin,
              HC_Power_GPIO_Port, HC_Power_Pin) != HC05_OK)
{
    Error_Handler();
}
```

> [!IMPORTANT]
> `MX_GPIO_Init()` y `MX_USARTx_UART_Init()` deben ejecutarse **antes** de `HC05_Init()`: la librería recibe el handle de la UART ya inicializado.
