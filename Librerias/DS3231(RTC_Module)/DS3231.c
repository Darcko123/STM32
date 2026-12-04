/**
 * @file RTC.c
 * @brief Implementación de la librería para el módulo RTC DS3231 utilizando I2C en STM32.
 *
 * @author Daniel Ruiz
 * @date Diciembre 03, 2026
 * @version 2.1.1
 */

#include "DS3231.h"

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static I2C_HandleTypeDef* DS3231_hi2c  =   NULL;  /**< Manejador de la interfaz I2C utilizado para comunicarse con el RTC */
static uint8_t     DS3231_Initialized  =   0;     /**< Bandera para verificar si el módulo está inicializado */

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

/**
 * @brief Convierte un número decimal a formato BCD.
 * 
 * @param val Valor en formato decimal.
 * @return Valor convertido a formato BCD.
 */
static uint8_t decToBcd(uint8_t val)
{
    return (uint8_t)((val / 10 * 16) + (val % 10));
}

/**
 * @brief Convierte un número en formato BCD a decimal.
 * 
 * @param val Valor en formato BCD.
 * @return Valor convertido a formato decimal.
 */
static uint8_t bcdToDec(uint8_t val)
{
    return (uint8_t)((val / 16 * 10) + (val % 16));
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

/**
 * @brief Inicializa el sensor DS3231 (RTC)
 * 
 * @param hi2c Puntero al handler de I2C utilizado para comunicarse con el módulo RTC.
 *
 * @details
 * - Configura el handler de I2C para la comunicación con el módulo RTC.
 * - No realiza configuraciones adicionales ya que el DS3231 está listo para usarse tras la alimentación.
 *
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_Init(I2C_HandleTypeDef* hi2c)
{
    if(hi2c == NULL)
    {
        return DS3231_ERROR;
    }

    DS3231_hi2c = hi2c;
    DS3231_Initialized = 1;

    return DS3231_OK;
}

/**
 * @brief Desinicializa el driver DS3231 y libera los recursos
 *
 * @return DS3231_Status_t Siempre retorna DS3231_OK
 */
DS3231_Status_t DS3231_DeInit(void)
{
	DS3231_hi2c			= NULL;
	DS3231_Initialized 	= 0U;

	return DS3231_OK;
}

/**
 * @brief Configura la hora y fecha en el módulo RTC.
 * 
 * @param time Puntero a una estructura DS3231_Time_t que contiene la hora y fecha a configurar.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_SetTime(DS3231_Time_t *time)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(time == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t set_time[7];
    set_time[0] = decToBcd(time->seconds);
    set_time[1] = decToBcd(time->minutes);
    set_time[2] = decToBcd(time->hour);
    set_time[3] = 0x01; // Day of week fijo en 1 (no se usa; el DS3231 lo requiere en el registro)
    set_time[4] = decToBcd(time->dayofmonth);
    set_time[5] = decToBcd(time->month);
    set_time[6] = decToBcd(time->year);

    if(HAL_I2C_Mem_Write(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_SECONDS, 1, set_time, 7, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    return DS3231_OK;
}

 /**
  * @brief Obtiene la hora y fecha actual desde el módulo RTC.
  *
  * @param time Puntero a una estructura TIME para almacenar la hora y fecha.
  * @return DS3231_Status_t
  */
DS3231_Status_t DS3231_GetTime(DS3231_Time_t *time)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(time == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t get_time[7];
    if(HAL_I2C_Mem_Read(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_SECONDS, 1, get_time, 7, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    time->seconds    = bcdToDec(get_time[0]);
    time->minutes    = bcdToDec(get_time[1]);
    time->hour       = bcdToDec(get_time[2]);
    time->dayofmonth = bcdToDec(get_time[4]);
    time->month      = bcdToDec(get_time[5] & 0x1F); // Bit 7 = Century; se descarta
    time->year       = bcdToDec(get_time[6]);

    return DS3231_OK;
}

/**
 * @brief Configura la Alarma 1 en el módulo RTC.
 * 
 * @param alarm1 Puntero a una estructura ALARM1 que contiene los valores de la alarma.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_SetAlarm1(DS3231_Alarm1_t *alarm1)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(alarm1 == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t set_alarm[3];

    set_alarm[0] = decToBcd(alarm1->seconds);
    set_alarm[1] = decToBcd(alarm1->minutes);
    set_alarm[2] = decToBcd(alarm1->hour);

    if(HAL_I2C_Mem_Write(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_ALARM1_SECONDS, 1, set_alarm, 3, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    return DS3231_OK;
}

/**
 * @brief Obtiene los valores de Alarma 1.
 * 
 * @param alarma1 Puntero a una estructura ALARM1 para almacenar los datos.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_GetAlarm1(DS3231_Alarm1_t *alarma1)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(alarma1 == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t get_alarm[3];

    if(HAL_I2C_Mem_Read(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_ALARM1_SECONDS, 1, get_alarm, 3, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    alarma1->seconds = bcdToDec(get_alarm[0]);
    alarma1->minutes = bcdToDec(get_alarm[1]);
    alarma1->hour    = bcdToDec(get_alarm[2]);

    return DS3231_OK;
}

/**
 * @brief Configura la Alarma 2 en el módulo RTC.
 * 
 * @param[in] alarm2 Puntero a una estructura ALARM2 que contiene los valores de la alarma.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_SetAlarm2(DS3231_Alarm2_t *alarm2)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(alarm2 == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t set_alarm[2];

    set_alarm[0] = decToBcd(alarm2->minutes);
    set_alarm[1] = decToBcd(alarm2->hour);

    if(HAL_I2C_Mem_Write(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_ALARM2_MINUTES, 1, set_alarm, 2, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    return DS3231_OK;
}

/**
 * @brief Obtiene los valores de Alarma 2.
 * 
 * @param alarma2 Puntero a una estructura ALARM2 para almacenar los datos.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_GetAlarm2(DS3231_Alarm2_t *alarma2)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(alarma2 == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t get_alarm[2];

    if(HAL_I2C_Mem_Read(DS3231_hi2c, DS3231_ADDRESS, DS3231_REG_ALARM2_MINUTES, 1, get_alarm, 2, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    alarma2->minutes = bcdToDec(get_alarm[0]);
    alarma2->hour    = bcdToDec(get_alarm[1]);

    return DS3231_OK;
}

/**
 * @brief Lee la temperatura interna del sensor DS3231.
 *
 * @details El DS3231 integra un sensor de temperatura que compensa su
 *          oscilador TCXO. Los datos residen en dos registros consecutivos:
 *
 *            - 0x11 (MSB): parte entera en complemento a dos (int8_t).
 *            - 0x12 (LSB): los dos bits más significativos (bits 7 y 6)
 *                          representan la fracción en múltiplos de 0.25 °C.
 *
 *          Tabla de conversión de la fracción:
 *            Bits [7:6] | Fracción (°C)
 *            -----------+---------------
 *               00      |  0.00
 *               01      |  0.25
 *               10      |  0.50
 *               11      |  0.75
 *
 *          La fracción es siempre positiva y se suma al MSB con signo
 *          (ej. -6.25 °C → MSB = -7, fracción = 0.75).
 *
 *          El campo `raw` almacena la temperatura escalada ×100 (sin punto
 *          flotante). `integer`/`fraction` están en signo-magnitud; entre
 *          -0.75 y -0.25 °C `integer` vale 0, así que el signo se toma de `raw`:
 *
 *            printf("%s%d.%02d °C", temp.raw < 0 ? "-" : "", abs(temp.integer), temp.fraction);
 *
 * @param[out] temp Puntero a la estructura DS3231_Temp_t donde se guardarán
 *                  los valores leídos.
 * @return DS3231_Status_t
 */
DS3231_Status_t DS3231_GetTemperature(DS3231_Temp_t *temp)
{
    if(DS3231_Initialized != 1)
    {
        return DS3231_NOT_INITIALIZED;
    }

    if(temp == NULL)
    {
        return DS3231_INVALID_PARAM;
    }

    uint8_t raw_bytes[2];

    /* Leer 2 bytes consecutivos a partir del registro 0x11 */
    if(HAL_I2C_Mem_Read(DS3231_hi2c, DS3231_ADDRESS, DS3231_TEMP_REG, 1, raw_bytes, 2, DS3231_MAX_BUSY_TIMEOUT) != HAL_OK)
    {
        return DS3231_ERROR;
    }

    /*
     * El valor es un entero de 10 bits en complemento a dos (resolución 0.25 °C):
     * MSB con signo + fracción siempre positiva (ej. -6.25 °C → MSB = -7, LSB = 0.75).
     * raw = MSB*100 + bits[7:6]*25 → centésimas de °C.
     */
    temp->raw = (int16_t)((int16_t)(int8_t)raw_bytes[0] * 100 + (raw_bytes[1] >> 6) * 25);

    /* Signo-magnitud para imprimir: -625 → integer = -6, fraction = 25 */
    temp->integer  = (int8_t)(temp->raw / 100);
    temp->fraction = (uint8_t)((temp->raw < 0 ? -temp->raw : temp->raw) % 100);

    return DS3231_OK;
}
