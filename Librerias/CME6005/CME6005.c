/**
 * @file CME6005.c
 *
 * @brief Implementación del driver para decodificación WWVB con el CME6005.
 *
 * @author Daniel Ruiz
 * @date   Diciembre 02, 2026
 * @version 2.0.0
 */

#include "CME6005.h"
#include <string.h>

// ============================================================================
// MACROS PRIVADAS
// ============================================================================

#define CME6005_BIT_CERO        0U      /**< Pulso ~200 ms */
#define CME6005_BIT_UNO         1U      /**< Pulso ~500 ms */
#define CME6005_BIT_MARCADOR    2U      /**< Pulso ~800 ms (marcador de posición) */
#define CME6005_BIT_INVALIDO    3U      /**< Pulso fuera de [CME6005_PULSE_MIN_MS, CME6005_PULSE_MAX_MS] */

// ============================================================================
// ENUMERACIONES PRIVADAS
// ============================================================================

/**
 * @brief Estados de la máquina de estados del decodificador WWVB.
 */
typedef enum {
    CME6005_STATE_POWER_DOWN = 0,   /**< Receptor apagado (PON = HIGH) */
    CME6005_STATE_SYNCING    = 1,   /**< Buscando dos marcadores 800 ms consecutivos */
    CME6005_STATE_RECEIVING  = 2    /**< Recibiendo bits de la trama */
} CME6005_State_t;

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

/**
 * @brief Posiciones de los marcadores dentro de la trama WWVB (NIST):
 *        0 = referencia de trama (FRM), 9/19/29/39/49 = P1 - P5, 59 = P0.
 */
static const uint8_t CME6005_PosMarcador[] = {0U, 9U, 19U, 29U, 39U, 49U, 59U};

static GPIO_TypeDef*            CME6005_PON_Port        = NULL;     /**< Puerto GPIO del pin PON */
static uint16_t                 CME6005_PON_Pin         = 0U;       /**< Pin GPIO de PON */
static volatile CME6005_State_t CME6005_estado          = CME6005_STATE_POWER_DOWN; /**< Compartido ISR ↔ main */
static uint8_t                  CME6005_trama[CME6005_FRAME_BITS];  /**< Bits recibidos de la trama en curso */
static uint8_t                  CME6005_bit_actual      = 0U;       /**< Posición del siguiente bit (0 - 59) */
static uint32_t                 CME6005_inicio_pulso    = 0U;       /**< Tick del último flanco de subida */
static uint8_t                  CME6005_marcadores      = 0U;       /**< Marcadores consecutivos vistos en SYNCING */
static CME6005_Tiempo_t         CME6005_tiempo;                     /**< Última trama válida decodificada */
static volatile uint8_t         CME6005_trama_lista     = 0U;       /**< La escribe la ISR, la lee main */
static volatile uint8_t         CME6005_trama_error     = 0U;       /**< Última trama descartada por rangos */
static uint8_t                  CME6005_Initialized     = 0U;       /**< Bandera para verificar si el módulo está inicializado */

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

/**
 * @brief Clasifica un pulso de NTCO según su duración.
 *
 * @param duracion_ms Duración medida en milisegundos.
 *
 * @return CME6005_BIT_CERO, _UNO, _MARCADOR o _INVALIDO.
 */
static uint8_t cme6005_ClasificarPulso(uint32_t duracion_ms)
{
    if ((duracion_ms < CME6005_PULSE_MIN_MS) || (duracion_ms > CME6005_PULSE_MAX_MS))
    {
        return CME6005_BIT_INVALIDO;
    }
    if (duracion_ms < CME6005_BIT0_THRESHOLD_MS) { return CME6005_BIT_CERO; }
    if (duracion_ms < CME6005_BIT1_THRESHOLD_MS) { return CME6005_BIT_UNO;  }

    return CME6005_BIT_MARCADOR;
}

/**
 * @brief Indica si la posición dada debe contener un marcador.
 *
 * @param pos Índice del bit (0 - 59).
 *
 * @return 1 si es posición de marcador, 0 si no.
 */
static uint8_t cme6005_EsPosicionMarcador(uint8_t pos)
{
    for (uint8_t i = 0U; i < sizeof(CME6005_PosMarcador); i++)
    {
        if (pos == CME6005_PosMarcador[i]) { return 1U; }
    }
    return 0U;
}

/**
 * @brief Convierte 4 bits consecutivos (pesos 8,4,2,1) en un dígito BCD.
 *
 * @param b Puntero al primer bit (el de peso 8).
 *
 * @return Valor 0 - 15; > 9 indica un dígito BCD inválido.
 */
static uint8_t cme6005_Bcd4(const uint8_t* b)
{
    return (uint8_t)(b[0] * 8U + b[1] * 4U + b[2] * 2U + b[3]);
}

/**
 * @brief Descarta la trama en curso y vuelve a buscar sincronía.
 *
 * No toca las banderas de trama lista/descartada: una trama ya decodificada
 * sigue disponible para CME6005_GetTime().
 */
static void cme6005_Resincronizar(void)
{
    CME6005_estado      = CME6005_STATE_SYNCING;
    CME6005_bit_actual  = 0U;
    CME6005_marcadores  = 0U;
    memset(CME6005_trama, 0, sizeof(CME6005_trama));
}

/**
 * @brief Decodifica la trama WWVB almacenada en CME6005_trama[].
 *
 *        Solo actualiza CME6005_tiempo si todos los dígitos BCD son <= 9 y
 *        minutos <= 59, horas <= 23 y día del año en 1 - 366.
 *
 *        Formato de trama WWVB (NIST):
 *
 *        Bit  Peso      Campo
 *        ---  --------  -----
 *          0    -       Marcador de referencia de trama (FRM)
 *        1-3  40,20,10  Minutos (decenas BCD)
 *          4    -       Sin uso
 *        5-8  8,4,2,1   Minutos (unidades BCD)
 *          9    -       Marcador P1
 *       10-11   -       Sin uso
 *       12-13 20,10     Horas (decenas BCD)
 *         14    -       Sin uso
 *       15-18  8,4,2,1  Horas (unidades BCD)
 *         19    -       Marcador P2
 *       20-21   -       Sin uso
 *       22-23 200,100   Día del año (centenas BCD)
 *         24    -       Sin uso
 *       25-28 80,40,20,10  Día del año (decenas BCD)
 *         29    -       Marcador P3
 *       30-33  8,4,2,1  Día del año (unidades BCD)
 *       34-35   -       Sin uso
 *       36-38  +,-,+    Signo UT1 (bits 36 y 38 = '+', bit 37 = '-')
 *         39    -       Marcador P4
 *       40-43 0.8,0.4,0.2,0.1  Corrección UT1 (en décimas de segundo)
 *         44    -       Sin uso
 *       45-48 80,40,20,10  Año (decenas BCD)
 *         49    -       Marcador P5
 *       50-53  8,4,2,1  Año (unidades BCD)
 *         54    -       Sin uso
 *         55    -       Indicador año bisiesto (LYI)
 *         56    -       Advertencia segundo intercalar (LSW)
 *       57-58   -       Bits DST (00 = estándar, 11 = verano, 10 = comienza hoy,
 *                                 01 = termina hoy)
 *         59    -       Marcador P0
 *
 * @return 1 si la trama es válida, 0 si se descartó.
 */
static uint8_t cme6005_DecodificarTrama(void)
{
    const uint8_t* b = CME6005_trama;
    CME6005_Tiempo_t t;

    /* Dígitos de 4 bits: un bit volteado puede dar valores 10 - 15 */
    uint8_t min_uni   = cme6005_Bcd4(&b[5]);
    uint8_t hora_uni  = cme6005_Bcd4(&b[15]);
    uint8_t dia_dec   = cme6005_Bcd4(&b[25]);
    uint8_t dia_uni   = cme6005_Bcd4(&b[30]);
    uint8_t valor_ut1 = cme6005_Bcd4(&b[40]);
    uint8_t anio_dec  = cme6005_Bcd4(&b[45]);
    uint8_t anio_uni  = cme6005_Bcd4(&b[50]);

    if ((min_uni > 9U) || (hora_uni > 9U) || (dia_dec > 9U) || (dia_uni > 9U) ||
        (valor_ut1 > 9U) || (anio_dec > 9U) || (anio_uni > 9U))
    {
        return 0U;
    }

    /* ---- Minutos (bits 1-8) ---- */
    t.minutos = (uint8_t)((b[1] * 4U + b[2] * 2U + b[3]) * 10U + min_uni);

    /* ---- Horas (bits 12-18) ---- */
    t.horas = (uint8_t)((b[12] * 2U + b[13]) * 10U + hora_uni);

    /* ---- Día del año (bits 22-33) ---- */
    t.dia_del_anio = (uint16_t)((b[22] * 2U + b[23]) * 100U + dia_dec * 10U + dia_uni);

    /* Las decenas de 3 y 2 bits se acotan con el rango del campo completo */
    if ((t.minutos > 59U) || (t.horas > 23U) ||
        (t.dia_del_anio < 1U) || (t.dia_del_anio > 366U))
    {
        return 0U;
    }

    /* ---- Año (bits 45-53) ---- */
    t.anio = (uint8_t)(anio_dec * 10U + anio_uni);

    /* ---- Corrección UT1 (bits 36-43) ---- */
    int8_t signo_ut1 = (b[36] == CME6005_BIT_UNO) ? 1 : -1;
    t.correccion_ut1 = (int8_t)(signo_ut1 * (int8_t)valor_ut1);

    /* ---- Indicadores (bits 55-58) ---- */
    t.anio_bisiesto      = b[55];
    t.segundo_intercalar = b[56];
    t.dst = (uint8_t)((b[57] << 1U) | b[58]);

    CME6005_tiempo = t;
    return 1U;
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

/**
 * @brief Inicializa el módulo CME6005.
 *
 * @param pon_port Puerto GPIO conectado a PON.
 * @param pon_pin  Pin GPIO conectado a PON.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_Init(GPIO_TypeDef* pon_port, uint16_t pon_pin)
{
    if (pon_port == NULL) { return CME6005_INVALID_PARAM; }

    // Re-Init: limpiar estado anterior. Se ignora a propósito: solo puede
    // devolver NOT_INITIALIZED, y aquí sabemos que sí lo está.
    if (CME6005_Initialized)
    {
        (void)CME6005_DeInit();
    }

    CME6005_PON_Port = pon_port;
    CME6005_PON_Pin  = pon_pin;
    CME6005_estado   = CME6005_STATE_POWER_DOWN;

    // Asegurar que el módulo inicie apagado
    HAL_GPIO_WritePin(CME6005_PON_Port, CME6005_PON_Pin, GPIO_PIN_SET);

    CME6005_Initialized = 1U;

    return CME6005_OK;
}

/**
 * @brief Desinicializa el módulo CME6005.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_DeInit(void)
{
    if (CME6005_Initialized != 1U) { return CME6005_NOT_INITIALIZED; }

    // Primero el estado: la ISR deja de procesar flancos
    CME6005_estado = CME6005_STATE_POWER_DOWN;
    HAL_GPIO_WritePin(CME6005_PON_Port, CME6005_PON_Pin, GPIO_PIN_SET);

    CME6005_trama_lista = 0U;
    CME6005_trama_error = 0U;
    CME6005_PON_Port    = NULL;
    CME6005_PON_Pin     = 0U;
    CME6005_Initialized = 0U;

    return CME6005_OK;
}

/**
 * @brief Enciende el receptor e inicia la sincronización.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_PowerOn(void)
{
    if (CME6005_Initialized != 1U) { return CME6005_NOT_INITIALIZED; }

    // PON activo en LOW → enciende el receptor
    HAL_GPIO_WritePin(CME6005_PON_Port, CME6005_PON_Pin, GPIO_PIN_RESET);

    // Esperar estabilización interna del CME6005 (típico 0.5 s, máx 2 s)
    HAL_Delay(CME6005_POWER_ON_DELAY_MS);

    cme6005_Resincronizar();
    CME6005_trama_lista = 0U;
    CME6005_trama_error = 0U;

    return CME6005_OK;
}

/**
 * @brief Apaga el receptor.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_PowerDown(void)
{
    if (CME6005_Initialized != 1U) { return CME6005_NOT_INITIALIZED; }

    // PON en HIGH → modo Power Down (consumo < 0.05 µA)
    HAL_GPIO_WritePin(CME6005_PON_Port, CME6005_PON_Pin, GPIO_PIN_SET);
    CME6005_estado = CME6005_STATE_POWER_DOWN;

    return CME6005_OK;
}

/**
 * @brief Reinicia la sincronización sin apagar el receptor.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_Reset(void)
{
    if (CME6005_Initialized != 1U) { return CME6005_NOT_INITIALIZED; }

    cme6005_Resincronizar();

    return CME6005_OK;
}

/**
 * @brief Callback de flanco de subida de NTCO (portadora cae).
 */
void CME6005_NTCO_RisingEdgeCallback(void)
{
    if ((CME6005_Initialized != 1U) || (CME6005_estado == CME6005_STATE_POWER_DOWN)) { return; }

    // Inicio del segundo WWVB: guardar el tick para medir la duración del pulso
    CME6005_inicio_pulso = HAL_GetTick();
}

/**
 * @brief Callback de flanco de bajada de NTCO (portadora se restaura).
 */
void CME6005_NTCO_FallingEdgeCallback(void)
{
    if ((CME6005_Initialized != 1U) || (CME6005_estado == CME6005_STATE_POWER_DOWN)) { return; }

    uint32_t duracion_ms = HAL_GetTick() - CME6005_inicio_pulso;
    uint8_t  tipo_bit    = cme6005_ClasificarPulso(duracion_ms);

    switch (CME6005_estado)
    {
        case CME6005_STATE_SYNCING:
            if (tipo_bit != CME6005_BIT_MARCADOR)
            {
                CME6005_marcadores = 0U;
                break;
            }

            CME6005_marcadores++;

            /*
             * Se requieren dos marcadores 800 ms seguidos:
             *   - Segundo 59: marcador P0
             *   - Segundo  0: marcador de referencia de trama (FRM)
             * Tras eso, el siguiente pulso corresponde al bit 1.
             */
            if (CME6005_marcadores >= 2U)
            {
                CME6005_trama[0]   = CME6005_BIT_MARCADOR;
                CME6005_bit_actual = 1U;
                CME6005_marcadores = 0U;
                CME6005_estado     = CME6005_STATE_RECEIVING;
            }
            break;

        case CME6005_STATE_RECEIVING:
            // Fuera de rango (no debería ocurrir) o ruido / timestamp viejo
            if ((CME6005_bit_actual >= CME6005_FRAME_BITS) || (tipo_bit == CME6005_BIT_INVALIDO))
            {
                cme6005_Resincronizar();
                break;
            }

            // Marcador solo en sus posiciones y datos solo fuera de ellas
            if (cme6005_EsPosicionMarcador(CME6005_bit_actual) != (tipo_bit == CME6005_BIT_MARCADOR))
            {
                cme6005_Resincronizar();
                break;
            }

            CME6005_trama[CME6005_bit_actual] = tipo_bit;
            CME6005_bit_actual++;

            if (CME6005_bit_actual >= CME6005_FRAME_BITS)
            {
                /*
                 * Seguir en RECEIVING: el siguiente pulso es el FRM de la trama
                 * siguiente, que ya se valida como posición 0. Una trama fuera
                 * de rango no rompe la sincronía (los marcadores fueron
                 * correctos), solo se descarta.
                 */
                if (cme6005_DecodificarTrama())
                {
                    CME6005_trama_lista = 1U;
                    CME6005_trama_error = 0U;
                }
                else
                {
                    CME6005_trama_error = 1U;
                }
                CME6005_bit_actual = 0U;
            }
            break;

        default:
            break;
    }
}

/**
 * @brief Indica si hay una trama decodificada disponible.
 *
 * @return 1 si hay trama lista, 0 en caso contrario.
 */
uint8_t CME6005_IsFrameReady(void)
{
    if (CME6005_Initialized != 1U) { return 0U; }

    return CME6005_trama_lista;
}

/**
 * @brief Copia el tiempo decodificado y consume la trama.
 *
 * @param[out] tiempo Puntero a la estructura donde se copiará el tiempo.
 *
 * @return CME6005_Status_t Estado de la operación.
 */
CME6005_Status_t CME6005_GetTime(CME6005_Tiempo_t* tiempo)
{
    if (tiempo == NULL)              { return CME6005_INVALID_PARAM;   }
    if (CME6005_Initialized != 1U)   { return CME6005_NOT_INITIALIZED; }

    CME6005_Status_t status = CME6005_OK;

    /*
     * Sección crítica: la ISR puede decodificar una trama nueva y sobrescribir
     * CME6005_tiempo / las banderas mientras se leen. Se guarda PRIMASK para no
     * rehabilitar interrupciones si el llamador ya las tenía deshabilitadas.
     */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (CME6005_trama_lista)
    {
        *tiempo = CME6005_tiempo;
        CME6005_trama_lista = 0U;   // La recepción continúa en la ISR
    }
    else if (CME6005_trama_error)
    {
        CME6005_trama_error = 0U;   // Se reporta una sola vez por trama descartada
        status = CME6005_FRAME_ERROR;
    }
    else
    {
        status = CME6005_NOT_READY;
    }

    __set_PRIMASK(primask);

    return status;
}
