/**
 * @file CME6005.c
 *
 * @brief Implementación del driver para decodificación WWVB con el CME6005.
 *
 * @author Daniel Ruiz
 * @date   Abril 20, 2026
 * @version 1.0.0
 */

#include "CME6005.h"
#include <string.h>

// ============================================================================
// DEFINICIONES INTERNAS
// ============================================================================

/** @brief Valor que indica un tipo de bit "0" (pulso ~200 ms). */
#define BIT_CERO 0U

/** @brief Valor que indica un tipo de bit "1" (pulso ~500 ms). */
#define BIT_UNO 1U

/** @brief Valor que indica un marcador de posición (pulso ~800 ms). */
#define BIT_MARCADOR 2U

/** @brief Pulso fuera de [WWVB_PULSE_MIN_MS, WWVB_PULSE_MAX_MS]. */
#define BIT_INVALIDO 3U

/**
 * @brief Posiciones de los marcadores de posición dentro de la trama WWVB.
 *        P0=0, P1=9, P2=19, P3=29, P4=39, P5=49.
 *        El segundo 59 es el marcador de referencia de trama (no lleva datos).
 */
static const uint8_t POSICIONES_MARCADOR[] = {0U, 9U, 19U, 29U, 39U, 49U, 59U};
#define NUM_MARCADORES                                                         \
		(sizeof(POSICIONES_MARCADOR) / sizeof(POSICIONES_MARCADOR[0]))

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static GPIO_TypeDef *PON_GPIO_Port = NULL;
static uint16_t PON_GPIO_Pin = 0;
static GPIO_TypeDef *NTCO_GPIO_Port = NULL;
static uint16_t NTCO_GPIO_Pin = 0;

static volatile WWVB_State_t CME6005_estado = WWVB_STATE_POWER_DOWN; /* Compartido ISR ↔ main */
static uint8_t CME6005_trama[WWVB_FRAME_BITS];
static uint8_t CME6005_bit_actual = 0;
static uint32_t CME6005_inicio_pulso = 0;
static uint8_t CME6005_marcadores_consecutivos = 0;
static WWVB_Tiempo_t CME6005_tiempo;
static volatile uint8_t CME6005_trama_lista = 0; /* La escribe la ISR, la lee main */
static volatile uint8_t CME6005_trama_error = 0; /* Última trama descartada por rangos */
static uint8_t CME6005_Initialized = 0;

// ============================================================================
// FUNCIONES PRIVADAS (IMPLEMENTACIÓN)
// ============================================================================

/**
 * @brief Clasifica un pulso de NTCO según su duración.
 *
 * @param duracion_ms Duración medida en milisegundos.
 * @return BIT_CERO, BIT_UNO, BIT_MARCADOR o BIT_INVALIDO.
 */
static uint8_t clasificar_pulso(uint32_t duracion_ms)
{
	if ((duracion_ms < WWVB_PULSE_MIN_MS) || (duracion_ms > WWVB_PULSE_MAX_MS))
	{
		return BIT_INVALIDO;
	}
	else if (duracion_ms < WWVB_BIT0_THRESHOLD_MS)
	{
		return BIT_CERO;
	}
	else if (duracion_ms < WWVB_BIT1_THRESHOLD_MS)
	{
		return BIT_UNO;
	}
	else
	{
		return BIT_MARCADOR;
	}
}

/**
 * @brief Indica si la posición dada debe contener un marcador de posición.
 *
 * @param pos Índice del bit (0 - 59).
 * @return 1 si es posición de marcador, 0 si no.
 */
static uint8_t es_posicion_marcador(uint8_t pos)
{
	for (uint8_t i = 0U; i < NUM_MARCADORES; i++)
	{
		if (pos == POSICIONES_MARCADOR[i])
		{
			return 1U;
		}
	}
	return 0U;
}

/**
 * @brief Convierte 4 bits consecutivos (pesos 8,4,2,1) en un dígito BCD.
 *
 * @param b Puntero al primer bit (el de peso 8).
 * @return Valor 0 - 15; > 9 indica un dígito BCD inválido.
 */
static uint8_t bcd4(const uint8_t *b)
{
	return (uint8_t)(b[0] * 8U + b[1] * 4U + b[2] * 2U + b[3]);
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
 *          0    -       Marcador P0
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
 *       36-38  +,-,+    Signo UTI (bits 36 y 38='+', bit37='-')
 *         39    -       Marcador P4
 *       40-43 0.8,0.4,0.2,0.1  Corrección UTI (en décimas de segundo)
 *         44    -       Sin uso
 *       45-48 80,40,20,10  Año (decenas BCD)
 *         49    -       Marcador P5
 *       50-53  8,4,2,1  Año (unidades BCD)
 *         54    -       Sin uso
 *         55    -       Indicador año bisiesto (LYI)
 *         56    -       Advertencia segundo intercalar (LSW)
 *       57-58   -       Bits DST (00=estándar, 11=verano, 10=comienza hoy,
 *                                 01=termina hoy)
 *         59    -       Marcador de referencia de trama (FRM)
 *
 * @return 1 si la trama es válida, 0 si se descartó.
 */
static uint8_t decodificar_trama(void)
{
	const uint8_t *b = CME6005_trama;
	WWVB_Tiempo_t t;

	/* Dígitos de 4 bits: un bit volteado puede dar valores 10 - 15 */
	uint8_t min_uni   = bcd4(&b[5]);
	uint8_t hora_uni  = bcd4(&b[15]);
	uint8_t dia_dec   = bcd4(&b[25]);
	uint8_t dia_uni   = bcd4(&b[30]);
	uint8_t valor_uti = bcd4(&b[40]);
	uint8_t anio_dec  = bcd4(&b[45]);
	uint8_t anio_uni  = bcd4(&b[50]);

	if ((min_uni > 9U) || (hora_uni > 9U) || (dia_dec > 9U) || (dia_uni > 9U) ||
		(valor_uti > 9U) || (anio_dec > 9U) || (anio_uni > 9U))
	{
		return 0U;
	}

	/* ---- Minutos (bits 1-8) ---- */
	t.minutos = (uint8_t)((b[1] * 4U + b[2] * 2U + b[3]) * 10U + min_uni);

	/* ---- Horas (bits 12-18) ---- */
	t.horas = (uint8_t)((b[12] * 2U + b[13]) * 10U + hora_uni);

	/* ---- Día del año (bits 22-33) ---- */
	t.dia_del_anio = (uint16_t)((b[22] * 2U + b[23]) * 100U + dia_dec * 10U +
			dia_uni);

	/* Las decenas de 3 y 2 bits se acotan con el rango del campo completo */
	if ((t.minutos > 59U) || (t.horas > 23U) ||
		(t.dia_del_anio < 1U) || (t.dia_del_anio > 366U))
	{
		return 0U;
	}

	/* ---- Año (bits 45-53) ---- */
	t.anio = (uint8_t)(anio_dec * 10U + anio_uni);

	/* ---- Corrección UTI (bits 36-43) ---- */
	int8_t signo_uti = (b[36] == BIT_UNO) ? 1 : -1;
	t.correccion_uti = signo_uti * (int8_t)valor_uti;

	/* ---- Indicadores (bits 55-58) ---- */
	t.anio_bisiesto = b[55];
	t.segundo_intercalar = b[56];
	t.dst = (uint8_t)((b[57] << 1U) | b[58]);

	CME6005_tiempo = t;
	return 1U;
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

CME6005_Status_t CME6005_Init(GPIO_TypeDef* pon_port,  uint16_t pon_pin,
		                          GPIO_TypeDef* ntco_port, uint16_t ntco_pin)
{
	if (pon_port == NULL || ntco_port == NULL)
	{
		return CME6005_ERROR;
	}

	PON_GPIO_Port = pon_port;
	PON_GPIO_Pin = pon_pin;
	NTCO_GPIO_Port = ntco_port;
	NTCO_GPIO_Pin = ntco_pin;

	CME6005_estado = WWVB_STATE_POWER_DOWN;

	/* Asegurar que el módulo inicie apagado */
	HAL_GPIO_WritePin(PON_GPIO_Port, PON_GPIO_Pin, GPIO_PIN_SET);

  CME6005_Initialized = 1;
	return CME6005_OK;
}

CME6005_Status_t CME6005_PowerOn(void)
{
	if (CME6005_Initialized != 1)
	{
		return CME6005_NOT_INITIALIZED;
	}

	/* PON activo en LOW → enciende el receptor */
	HAL_GPIO_WritePin(PON_GPIO_Port, PON_GPIO_Pin, GPIO_PIN_RESET);

	/* Esperar estabilización interna del CME6005 (típico 0.5 s, máx 2 s) */
	HAL_Delay(CME6005_POWER_ON_DELAY_MS);

	CME6005_estado = WWVB_STATE_SYNCING;
	CME6005_bit_actual = 0U;
	CME6005_marcadores_consecutivos = 0U;
	CME6005_trama_lista = 0U;
	CME6005_trama_error = 0U;

	return CME6005_OK;
}

CME6005_Status_t CME6005_PowerDown(void)
{
	if (CME6005_Initialized != 1)
	{
		return CME6005_NOT_INITIALIZED;
	}

	/* PON en HIGH → modo Power Down (consumo <0.05 µA) */
	HAL_GPIO_WritePin(PON_GPIO_Port, PON_GPIO_Pin, GPIO_PIN_SET);
	CME6005_estado = WWVB_STATE_POWER_DOWN;

	return CME6005_OK;
}

CME6005_Status_t CME6005_Reset(void)
{
	if (CME6005_Initialized != 1)
	{
		return CME6005_NOT_INITIALIZED;
	}

	CME6005_estado = WWVB_STATE_SYNCING;
	CME6005_bit_actual = 0U;
	CME6005_marcadores_consecutivos = 0U;
	memset(CME6005_trama, 0, sizeof(CME6005_trama));

	return CME6005_OK;
}

void CME6005_NTCO_RisingEdgeCallback(void)
{
	if ((CME6005_Initialized != 1) || (CME6005_estado == WWVB_STATE_POWER_DOWN))
	{
		return;
	}

	/*
	 * Flanco de subida de NTCO = inicio del segundo WWVB.
	 * La portadora del transmisor cae → el IC eleva NTCO.
	 * Registrar el timestamp para medir la duración del pulso.
	 */
	CME6005_inicio_pulso = HAL_GetTick();
}

void CME6005_NTCO_FallingEdgeCallback(void)
{
	if (!CME6005_Initialized || CME6005_estado == WWVB_STATE_POWER_DOWN)
	{
		return;
	}

	uint32_t duracion_ms = HAL_GetTick() - CME6005_inicio_pulso;
	uint8_t tipo_bit = clasificar_pulso(duracion_ms);

	switch (CME6005_estado)
	{
		case WWVB_STATE_SYNCING:
			/* ---------------------------------------------------------- */
			if (tipo_bit == BIT_MARCADOR)
			{
				CME6005_marcadores_consecutivos++;

				/*
				 * Se requieren dos marcadores 800 ms seguidos:
				 *   - Segundo 59: marcador de referencia de trama (FRM)
				 *   - Segundo  0: marcador P0
				 * Tras eso, el siguiente pulso corresponde al bit 1.
				 */
				if (CME6005_marcadores_consecutivos >= 2U)
				{
					CME6005_trama[0] = BIT_MARCADOR;
					CME6005_bit_actual = 1U;
					CME6005_marcadores_consecutivos = 0U;
					CME6005_estado = WWVB_STATE_RECEIVING;
				}
			}
			else
			{
				CME6005_marcadores_consecutivos = 0U;
			}
			break;

			/* ---------------------------------------------------------- */
		case WWVB_STATE_RECEIVING:
			/* ---------------------------------------------------------- */
			if (CME6005_bit_actual >= WWVB_FRAME_BITS)
			{
				/* No debería ocurrir; reiniciar sincronización */
				CME6005_Reset();
				break;
			}

			/* Ruido o timestamp viejo: la trama ya no es confiable */
			if (tipo_bit == BIT_INVALIDO)
			{
				CME6005_Reset();
				break;
			}

			CME6005_trama[CME6005_bit_actual] = tipo_bit;

			/*
			 * Marcador solo en sus posiciones (0, 9, 19, 29, 39, 49, 59) y
			 * datos solo fuera de ellas; cualquier otro caso es error.
			 */
			if (es_posicion_marcador(CME6005_bit_actual) !=
				(tipo_bit == BIT_MARCADOR))
			{
				CME6005_Reset();
				break;
			}

			CME6005_bit_actual++;

			if (CME6005_bit_actual >= WWVB_FRAME_BITS)
			{
				/*
				 * Seguir en RECEIVING: el siguiente pulso es el marcador P0
				 * de la trama siguiente, que ya se valida como posición 0.
				 * Una trama fuera de rango no rompe la sincronía (los
				 * marcadores fueron correctos), solo se descarta.
				 */
				if (decodificar_trama())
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

			/* ---------------------------------------------------------- */
		default:
			break;
			/* ---------------------------------------------------------- */
	}
}

uint8_t CME6005_IsFrameReady(void)
{
	if (CME6005_Initialized != 1)
	{
		return 0U;
	}
	return CME6005_trama_lista;
}

CME6005_Status_t CME6005_GetTime(WWVB_Tiempo_t* tiempo_out)
{
	if (CME6005_Initialized != 1)
	{
		return CME6005_NOT_INITIALIZED;
	}

	CME6005_Status_t status = CME6005_OK;

	/*
	 * Sección crítica: la ISR puede decodificar una trama nueva y sobrescribir
	 * CME6005_tiempo / las banderas mientras se leen. Se guarda PRIMASK para no
	 * rehabilitar interrupciones si el llamador ya las tenía deshabilitadas.
	 */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();

	if (!CME6005_trama_lista)
	{
		if (CME6005_trama_error)
		{
			/* Se reporta una sola vez por trama descartada */
			CME6005_trama_error = 0U;
			status = CME6005_FRAME_ERROR;
		}
		else
		{
			status = CME6005_NOT_READY;
		}
	}
	else
	{
		if (tiempo_out != NULL)
		{
			memcpy(tiempo_out, &CME6005_tiempo, sizeof(WWVB_Tiempo_t));
		}

		/* La recepción continúa en la ISR; solo se consume la trama */
		CME6005_trama_lista = 0U;
	}

	__set_PRIMASK(primask);

	return status;
}
