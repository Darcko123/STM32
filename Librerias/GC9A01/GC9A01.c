/**
 * @file GC9A01.c
 *
 * @brief Driver del controlador LCD GC9A01 (panel redondo 240x240) sobre interfaz SPI.
 *
 * @details Traducción a STM32 HAL de la librería Arduino_GC9A01 (Arduino_GFX),
 *          usando un pin DC dedicado para distinguir comando/dato en el bus SPI.
 *
 * @author Daniel Ruiz
 * @date Diciembre 14, 2026
 * @version 1.0.0
 */

#include "GC9A01.h"

// ============================================================================
// MACROS PRIVADAS
// ============================================================================

// ============================================================================
// VARIABLES PRIVADAS
// ============================================================================

static SPI_HandleTypeDef*   GC9A01_hspi             = NULL; /**< Handle de SPI utilizado para comunicarse con el GC9A01 */
static GPIO_TypeDef*        GC9A01_CS_GPIO_Port     = NULL; /**< Puerto GPIO del pin CS del GC9A01  */
static uint16_t             GC9A01_CS_Pin           = 0;    /**< Pin GPIO del pin CS del GC9A01     */
static GPIO_TypeDef*        GC9A01_DC_GPIO_Port     = NULL; /**< Puerto GPIO del pin DC del GC9A01  */
static uint16_t             GC9A01_DC_Pin           = 0;    /**< Pin GPIO del pin DC del GC9A01     */
static GPIO_TypeDef*        GC9A01_RST_GPIO_Port    = NULL; /**< Puerto GPIO del pin RST del GC9A01 */
static uint16_t             GC9A01_RST_Pin          = 0;    /**< Pin GPIO del pin RST del GC9A01    */
static uint8_t              GC9A01_Initialized      = 0U;   /**< Bandera para verificar si el módulo está inicializado */

static uint16_t             GC9A01_x                = 0U;   /**< Columna del cursor de texto activo                        */
static uint16_t             GC9A01_y                = 0U;   /**< Fila    del cursor de texto activo                        */

static uint16_t             GC9A01_CurrentW         = 0U;   /**< Ancho de la ventana de direccionamiento activa */
static uint16_t             GC9A01_CurrentH         = 0U;   /**< Alto de la ventana de direccionamiento activa  */
static uint16_t             GC9A01_CurrentX         = 0xFFFFU; /**< Columna de inicio cacheada (0xFFFF = inválida, fuerza primer envío) */
static uint16_t             GC9A01_CurrentY         = 0xFFFFU; /**< Fila de inicio cacheada (0xFFFF = inválida, fuerza primer envío)      */

static uint16_t             GC9A01_Width            = GC9A01_WIDTH;  /**< Ancho lógico de la pantalla, según la rotación activa */
static uint16_t             GC9A01_Height           = GC9A01_HEIGHT; /**< Alto lógico de la pantalla, según la rotación activa  */

// ============================================================================
// FUNCIONES PRIVADAS
// ============================================================================

/**
 * @brief Transmite un bloque de bytes al GC9A01 por el periférico SPI configurado.
 */
static GC9A01_Status_t gc9a01_SPI_Send(uint8_t* data, uint16_t size)
{
    return (HAL_SPI_Transmit(GC9A01_hspi, data, size, 5000U) == HAL_OK)
           ? GC9A01_OK : GC9A01_ERROR;
}

/**
 * @brief Inicia una transacción SPI con el GC9A01 (CS bajo). Equivalente a BEGIN_WRITE.
 */
static void gc9a01_Select(void)
{
    HAL_GPIO_WritePin(GC9A01_CS_GPIO_Port, GC9A01_CS_Pin, GPIO_PIN_RESET);
}

/**
 * @brief Finaliza la transacción SPI con el GC9A01 (CS alto). Equivalente a END_WRITE.
 */
static void gc9a01_Unselect(void)
{
    HAL_GPIO_WritePin(GC9A01_CS_GPIO_Port, GC9A01_CS_Pin, GPIO_PIN_SET);
}

/**
 * @brief Envía un byte de comando (DC bajo) asumiendo CS ya bajo (transacción abierta).
 */
static GC9A01_Status_t gc9a01_WriteCommandRaw(uint8_t cmd)
{
    HAL_GPIO_WritePin(GC9A01_DC_GPIO_Port, GC9A01_DC_Pin, GPIO_PIN_RESET);
    return gc9a01_SPI_Send(&cmd, 1U);
}

/**
 * @brief Envía un byte de dato (DC alto) asumiendo CS ya bajo (transacción abierta).
 */
static GC9A01_Status_t gc9a01_WriteDataRaw(uint8_t data)
{
    HAL_GPIO_WritePin(GC9A01_DC_GPIO_Port, GC9A01_DC_Pin, GPIO_PIN_SET);
    return gc9a01_SPI_Send(&data, 1U);
}

/**
 * @brief Envía un byte de comando al GC9A01 en su propia transacción (CS bajo→alto).
 */
static GC9A01_Status_t gc9a01_SendCommand(uint8_t cmd)
{
    GC9A01_Status_t status;
    gc9a01_Select();
    status = gc9a01_WriteCommandRaw(cmd);
    gc9a01_Unselect();
    return status;
}

/**
 * @brief Envía un comando seguido de un byte de dato manteniendo CS bajo entre ambos.
 */
static GC9A01_Status_t gc9a01_WriteCmdData8(uint8_t cmd, uint8_t data)
{
    GC9A01_Status_t status;
    gc9a01_Select();
    status = gc9a01_WriteCommandRaw(cmd);
    status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw(data) : status;
    gc9a01_Unselect();
    return status;
}

/**
 * @brief Secuencia de registros de inicialización del GC9A01.
 *
 * @details Formato de cada registro: @c cmd, @c n, @c data[n]. Traducida de
 *          @c gc9a01_init_operations (Arduino_GFX, Arduino_GC9A01.h):
 *          WRITE_COMMAND_8 -> n = 0, WRITE_C8_D8 -> n = 1, WRITE_C8_D16 -> n = 2,
 *          WRITE_BYTES -> n = longitud indicada.
 *
 *          0xFE/0xEF habilitan el acceso a los registros internos ("Inter Register
 *          Enable 1/2"); el resto son ajustes de potencia, gamma (0xF0-0xF3) y GIP
 *          propios del panel.
 *
 * @note SLPOUT (0x11) y DISPON (0x29) NO están en la tabla: necesitan retardos entre medias
 *       y los emite gc9a01_RunInitSequence().
 */
static const uint8_t GC9A01_InitTable[] = {
    0xEF, 0,
    0xEB, 1, 0x14,
    0xFE, 0,
    0xEF, 0,
    0xEB, 1, 0x14,
    0x84, 1, 0x40,
    0x85, 1, 0xFF,
    0x86, 1, 0xFF,
    0x87, 1, 0xFF,
    0x88, 1, 0x0A,
    0x89, 1, 0x21,
    0x8A, 1, 0x00,
    0x8B, 1, 0x80,
    0x8C, 1, 0x01,
    0x8D, 1, 0x01,
    0x8E, 1, 0xFF,
    0x8F, 1, 0xFF,
    0xB6, 2, 0x00, 0x20,
    0x3A, 1, 0x05,                                  /* COLMOD: RGB565, 16 bpp */
    0x90, 4, 0x08, 0x08, 0x08, 0x08,
    0xBD, 1, 0x06,
    0xBC, 1, 0x00,
    0xFF, 3, 0x60, 0x01, 0x04,
    0xC3, 1, 0x13,
    0xC4, 1, 0x13,
    0xC9, 1, 0x22,
    0xBE, 1, 0x11,
    0xE1, 2, 0x10, 0x0E,
    0xDF, 3, 0x21, 0x0C, 0x02,
    0xF0, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,    /* Gamma */
    0xF1, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    0xF2, 6, 0x45, 0x09, 0x08, 0x08, 0x26, 0x2A,
    0xF3, 6, 0x43, 0x70, 0x72, 0x36, 0x37, 0x6F,
    0xED, 2, 0x1B, 0x0B,
    0xAE, 1, 0x77,
    0xCD, 1, 0x63,
    0x70, 9, 0x07, 0x07, 0x04, 0x0E, 0x0F, 0x09, 0x07, 0x08, 0x03,
    0xE8, 1, 0x34,
    0x62, 12, 0x18, 0x0D, 0x71, 0xED, 0x70, 0x70, 0x18, 0x0F, 0x71, 0xEF, 0x70, 0x70,
    0x63, 12, 0x18, 0x11, 0x71, 0xF1, 0x70, 0x70, 0x18, 0x13, 0x71, 0xF3, 0x70, 0x70,
    0x64, 7, 0x28, 0x29, 0xF1, 0x01, 0xF1, 0x00, 0x07,
    0x66, 10, 0x3C, 0x00, 0xCD, 0x67, 0x45, 0x45, 0x10, 0x00, 0x00, 0x00,
    0x67, 10, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x01, 0x54, 0x10, 0x32, 0x98,
    0x74, 7, 0x10, 0x85, 0x80, 0x00, 0x00, 0x4E, 0x00,
    0x98, 2, 0x3E, 0x07,
    0x35, 0,                                        /* TEON */
};

/**
 * @brief Reproduce GC9A01_InitTable por el bus SPI y remata con SLPOUT/DISPON.
 *
 * @details Toda la tabla viaja en una única transacción (CS bajo de principio a fin),
 *          igual que el BEGIN_WRITE/END_WRITE de la referencia.
 */
static GC9A01_Status_t gc9a01_RunInitSequence(void)
{
    GC9A01_Status_t st = GC9A01_OK;
    uint16_t i = 0U;

    gc9a01_Select();

    while ((i < sizeof(GC9A01_InitTable)) && (st == GC9A01_OK))
    {
        uint8_t cmd = GC9A01_InitTable[i++];
        uint8_t n   = GC9A01_InitTable[i++];
        uint8_t k;

        st = gc9a01_WriteCommandRaw(cmd);

        /* El índice avanza siempre el registro completo para no desalinear la tabla */
        for (k = 0U; k < n; k++)
        {
            if (st == GC9A01_OK) { st = gc9a01_WriteDataRaw(GC9A01_InitTable[i]); }
            i++;
        }
    }

    st = (st == GC9A01_OK) ? gc9a01_WriteCommandRaw(GC9A01_CMD_SLPOUT) : st;
    if (st == GC9A01_OK) { HAL_Delay(GC9A01_SLPOUT_DELAY); }
    st = (st == GC9A01_OK) ? gc9a01_WriteCommandRaw(GC9A01_CMD_DISPON) : st;

    gc9a01_Unselect();
    if (st != GC9A01_OK) { return st; }

    HAL_Delay(GC9A01_DISPON_DELAY);

    return GC9A01_OK;
}

/**
 * @brief Establece la ventana de direccionamiento activa para la siguiente escritura en RAM.
 *
 * @note En el camino exitoso deja CS bajo con RAMWR activo: los datos de píxel que
 *       siguen deben enviarse en la misma transacción, y es quien los envía quien
 *       libera CS.
 *
 * @param x Columna inicial de la ventana.
 * @param y Fila inicial de la ventana.
 * @param w Ancho de la ventana en píxeles.
 * @param h Alto de la ventana en píxeles.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
static GC9A01_Status_t gc9a01_WriteAddrWindow(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    GC9A01_Status_t status = GC9A01_OK;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    gc9a01_Select();

    if ((x != GC9A01_CurrentX) || (w != GC9A01_CurrentW) || (y != GC9A01_CurrentY) || (h != GC9A01_CurrentH))
    {
        /* GRAM de 240x240 sin offset: el panel es cuadrado, así que con MV=1 los
         * límites de CASET/RASET siguen siendo los mismos. */
        uint16_t xe = x + w - 1U;
        uint16_t ye = y + h - 1U;

        /* Una ventana fuera de la GRAM (o con w/h = 0, que desborda xe/ye) no se
         * dibuja: el controlador daría la vuelta por los contadores de dirección. */
        if ((w == 0U) || (h == 0U) || (xe >= GC9A01_WIDTH) || (ye >= GC9A01_HEIGHT))
        {
            gc9a01_Unselect();
            return GC9A01_INVALID_PARAM;
        }

        status = gc9a01_WriteCommandRaw(GC9A01_CMD_CASET);
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(x >> 8)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(x & 0xFFU)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(xe >> 8)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(xe & 0xFFU)) : status;

        status = (status == GC9A01_OK) ? gc9a01_WriteCommandRaw(GC9A01_CMD_RASET) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(y >> 8)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(y & 0xFFU)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(ye >> 8)) : status;
        status = (status == GC9A01_OK) ? gc9a01_WriteDataRaw((uint8_t)(ye & 0xFFU)) : status;

        if (status != GC9A01_OK)
        {
            /* CASET pudo llegar al panel aunque RASET fallara: invalidar la caché
             * para que la siguiente ventana se reenvíe completa. */
            GC9A01_CurrentX = 0xFFFFU;
            gc9a01_Unselect();
            return status;
        }

        GC9A01_CurrentX = x;
        GC9A01_CurrentY = y;
        GC9A01_CurrentW = w;
        GC9A01_CurrentH = h;
    }

    /* NO se libera CS en el camino exitoso: RAMWR y los píxeles deben viajar en la
     * misma transacción. Si el propio RAMWR falla, el llamante no seguirá enviando
     * datos, así que se libera aquí para no dejar el bus ocupado. */
    status = gc9a01_WriteCommandRaw(GC9A01_CMD_RAMWR);
    if (status != GC9A01_OK)
    {
        gc9a01_Unselect();
    }
    return status;
}

/**
 * @brief Envía un único píxel de color (RGB565, MSB primero) tras gc9a01_WriteAddrWindow().
 *
 * @note Asume CS bajo con RAMWR activo (lo deja así gc9a01_WriteAddrWindow). Es esta
 *       función quien libera CS al terminar.
 */
static GC9A01_Status_t gc9a01_SendColor(uint16_t color)
{
    uint8_t data[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xFFU) };
    GC9A01_Status_t status;

    HAL_GPIO_WritePin(GC9A01_DC_GPIO_Port, GC9A01_DC_Pin, GPIO_PIN_SET);
    status = gc9a01_SPI_Send(data, 2U);
    gc9a01_Unselect();
    return status;
}

/** Número de píxeles por ráfaga SPI en gc9a01_FillColor() (2 bytes/píxel -> buffer de GC9A01_FILL_CHUNK*2 bytes). */
#define GC9A01_FILL_CHUNK   64U

/**
 * @brief Repite un color RGB565 @p count veces dentro de una única transacción SPI (CS permanece bajo).
 *
 * @details Equivalente a writeFillRectPreclipped() de Arduino_GFX, pero evitando el costo de
 *          togglear CS por cada píxel: se asume que gc9a01_WriteAddrWindow() ya dejó al panel
 *          en RAMWR con CS bajo, y se mantiene la transacción abierta durante todo el volcado.
 *          Es esta función quien libera CS al terminar.
 *
 *          Para reducir el overhead por llamada de HAL_SPI_Transmit, el color se replica en un
 *          buffer de GC9A01_FILL_CHUNK píxeles y se envía en ráfagas, en lugar de 2 bytes por vez.
 */
static GC9A01_Status_t gc9a01_FillColor(uint16_t color, uint32_t count)
{
    uint8_t buf[GC9A01_FILL_CHUNK * 2U];
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFFU);
    GC9A01_Status_t status = GC9A01_OK;
    uint16_t i;

    /* Precargar el buffer con el color repetido */
    for (i = 0U; i < sizeof(buf); i += 2U)
    {
        buf[i]      = hi;
        buf[i + 1U] = lo;
    }

    HAL_GPIO_WritePin(GC9A01_DC_GPIO_Port, GC9A01_DC_Pin, GPIO_PIN_SET);
    while ((count > 0U) && (status == GC9A01_OK))
    {
        uint32_t chunk = (count > GC9A01_FILL_CHUNK) ? GC9A01_FILL_CHUNK : count;
        status = gc9a01_SPI_Send(buf, (uint16_t)(chunk * 2U));
        count -= chunk;
    }
    gc9a01_Unselect();

    return status;
}

/**
 * @brief Escribe un píxel cuyas coordenadas ya se validaron dentro de la pantalla
 *        (equivalente a writePixelPreclipped() de Arduino_GFX).
 */
static GC9A01_Status_t gc9a01_WritePixelPreclipped(int16_t x, int16_t y, uint16_t color)
{
    GC9A01_Status_t status = gc9a01_WriteAddrWindow((uint16_t)x, (uint16_t)y, 1U, 1U);
    return (status == GC9A01_OK) ? gc9a01_SendColor(color) : status;
}

/**
 * @brief Escribe un píxel con coordenadas de 32 bits, recortando contra los límites de la pantalla.
 *
 * @details GC9A01_WritePixel() recibe coordenadas int16_t: convertir sin más una coordenada
 *          de 32 bits fuera del rango [-32768, 32767] desbordaría y "reentraría" en pantalla,
 *          pintando un píxel donde no toca. Esta variante recorta en 32 bits y solo entonces
 *          convierte, de modo que el recorte de las primitivas con semiejes grandes es exacto.
 */
static GC9A01_Status_t gc9a01_WritePixelClipped(int32_t x, int32_t y, uint16_t color)
{
    if ((x < 0) || (y < 0) || (x >= (int32_t)GC9A01_GetWidth()) || (y >= (int32_t)GC9A01_GetHeight()))
    {
        return GC9A01_OK; /* Fuera de los límites: se descarta silenciosamente */
    }

    return GC9A01_WritePixel((int16_t)x, (int16_t)y, color);
}

/**
 * @brief Dibuja una línea diagonal mediante el algoritmo de Bresenham, píxel a píxel.
 *
 * @details Traducción de Arduino_GFX::writeSlashLine(), usado internamente por
 *          GC9A01_DrawLine() cuando la línea no es perfectamente horizontal ni vertical.
 *
 *          Recibe coordenadas int16_t pero opera en int32_t: con extremos muy separados
 *          (más de 32767 px) dx/err desbordarían en 16 bits, y con x1 = INT16_MAX el
 *          contador del bucle daría la vuelta sin terminar nunca.
 *
 * @note ponytail: recorre también los píxeles fuera de pantalla (GC9A01_WritePixel los
 *       descarta); recortar la línea antes (Cohen-Sutherland) si se dibujan líneas
 *       enormes con frecuencia.
 */
static GC9A01_Status_t gc9a01_DrawSlashLine(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int32_t dx, dy, err, step, tmp;
    bool steep = ((y1 > y0) ? (y1 - y0) : (y0 - y1)) > ((x1 > x0) ? (x1 - x0) : (x0 - x1));

    if (steep)
    {
        tmp = x0; x0 = y0; y0 = tmp;
        tmp = x1; x1 = y1; y1 = tmp;
    }

    if (x0 > x1)
    {
        tmp = x0; x0 = x1; x1 = tmp;
        tmp = y0; y0 = y1; y1 = tmp;
    }

    dx = x1 - x0;
    dy = (y1 > y0) ? (y1 - y0) : (y0 - y1);
    err = dx >> 1;
    step = (y0 < y1) ? 1 : -1;

    for (; (x0 <= x1) && (status == GC9A01_OK); x0++)
    {
        status = steep ? GC9A01_WritePixel((int16_t)y0, (int16_t)x0, color)
                       : GC9A01_WritePixel((int16_t)x0, (int16_t)y0, color);
        err -= dy;
        if (err < 0)
        {
            err += dx;
            y0 += step;
        }
    }

    return status;
}

/**
 * @brief Dibuja uno o más cuadrantes del contorno de un círculo, usado por GC9A01_DrawRoundRect()
 *        para trazar las cuatro esquinas (equivalente a Adafruit_GFX::drawCircleHelper()).
 */
static GC9A01_Status_t gc9a01_DrawCircleHelper(int16_t x0, int16_t y0, int16_t r, uint8_t cornername, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;

    while ((x < y) && (status == GC9A01_OK))
    {
        if (f >= 0)
        {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        if (cornername & 0x4)
        {
            status = GC9A01_WritePixel(x0 + x, y0 + y, color);
            status = (status == GC9A01_OK) ? GC9A01_WritePixel(x0 + y, y0 + x, color) : status;
        }
        if ((cornername & 0x2) && (status == GC9A01_OK))
        {
            status = GC9A01_WritePixel(x0 + x, y0 - y, color);
            status = (status == GC9A01_OK) ? GC9A01_WritePixel(x0 + y, y0 - x, color) : status;
        }
        if ((cornername & 0x8) && (status == GC9A01_OK))
        {
            status = GC9A01_WritePixel(x0 - y, y0 + x, color);
            status = (status == GC9A01_OK) ? GC9A01_WritePixel(x0 - x, y0 + y, color) : status;
        }
        if ((cornername & 0x1) && (status == GC9A01_OK))
        {
            status = GC9A01_WritePixel(x0 - y, y0 - x, color);
            status = (status == GC9A01_OK) ? GC9A01_WritePixel(x0 - x, y0 - y, color) : status;
        }
    }

    return status;
}

/**
 * @brief Rellena uno o más cuadrantes de un círculo mediante franjas verticales, usado por
 *        GC9A01_DrawFilledRoundRect() para las cuatro esquinas (equivalente a
 *        Adafruit_GFX::fillCircleHelper()).
 */
static GC9A01_Status_t gc9a01_FillCircleHelper(int16_t x0, int16_t y0, int16_t r, uint8_t corners, int16_t delta, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;
    int16_t px = x;
    int16_t py = y;

    delta++;

    while ((x < y) && (status == GC9A01_OK))
    {
        if (f >= 0)
        {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;

        if (x < (y + 1))
        {
            if (corners & 1)
            {
                status = GC9A01_DrawFastVLine(x0 + x, y0 - y, (2 * y) + delta, color);
            }
            if ((corners & 2) && (status == GC9A01_OK))
            {
                status = GC9A01_DrawFastVLine(x0 - x, y0 - y, (2 * y) + delta, color);
            }
        }
        if ((y != py) && (status == GC9A01_OK))
        {
            if (corners & 1)
            {
                status = GC9A01_DrawFastVLine(x0 + py, y0 - px, (2 * px) + delta, color);
            }
            if ((corners & 2) && (status == GC9A01_OK))
            {
                status = GC9A01_DrawFastVLine(x0 - py, y0 - px, (2 * px) + delta, color);
            }
            py = y;
        }
        px = x;
    }

    return status;
}

/**
 * @brief Rellena un tramo horizontal con coordenadas de 32 bits, recortando contra los límites
 *        de la pantalla.
 *
 * @details El recorte previo en 32 bits evita dos problemas de las primitivas con semiejes
 *          grandes: el desbordamiento de la longitud del tramo al convertirla a int16_t, y el
 *          desbordamiento de la coordenada inicial (que, al desbordar, "reentraría" en la
 *          pantalla y pintaría píxeles donde no toca).
 *
 *          El tramo ya recortado se delega en GC9A01_DrawFastHLine(), que lo escribe con una
 *          sola transacción SPI (ventana + ráfaga de datos).
 */
static GC9A01_Status_t gc9a01_DrawHSpanClipped(int32_t xL, int32_t xR, int32_t y, uint16_t color)
{
    int32_t tmp;

    if ((y < 0) || (y >= (int32_t)GC9A01_Height))
    {
        return GC9A01_OK; /* Fuera de los límites: se descarta silenciosamente */
    }

    if (xL > xR) { tmp = xL; xL = xR; xR = tmp; }
    if (xL < 0) { xL = 0; }
    if (xR > (int32_t)GC9A01_Width - 1) { xR = (int32_t)GC9A01_Width - 1; }
    if (xL > xR)
    {
        return GC9A01_OK; /* El tramo queda completamente fuera de pantalla */
    }

    return GC9A01_DrawFastHLine((int16_t)xL, (int16_t)y, (int16_t)(xR - xL + 1), color);
}

/* ============================================================================
 * ARCOS
 * ========================================================================= */
/**
 * @brief Calcula el seno y el coseno de un ángulo expresado en grados.
 *
 * @details En los múltiplos de 90° se devuelven valores exactos: sinf()/cosf()
 *          dejan un residuo del orden de 1e-7 que, al dividir por el seno para
 *          obtener el borde del sector, desplaza el corte un píxel hacia un
 *          lado. El redondeo a los valores exactos elimina ese desplazamiento.
 *
 * @param[in]  deg   Ángulo en grados (cualquier valor; se normaliza a [0,360)).
 * @param[out] sin_t Seno del ángulo.
 * @param[out] cos_t Coseno del ángulo.
 */
static void gc9a01_ArcSinCos(float deg, float* sin_t, float* cos_t)
{
    float r = fmodf(deg, 360.0f);
    if (r < 0.0f) { r += 360.0f; }

    if      ((r < 0.001f)  || (r > 359.999f)) { *sin_t =  0.0f; *cos_t =  1.0f; }
    else if ((r > 89.999f)  && (r < 90.001f))  { *sin_t =  1.0f; *cos_t =  0.0f; }
    else if ((r > 179.999f) && (r < 180.001f)) { *sin_t =  0.0f; *cos_t = -1.0f; }
    else if ((r > 269.999f) && (r < 270.001f)) { *sin_t = -1.0f; *cos_t =  0.0f; }
    else
    {
        *sin_t = sinf(r * 0.0174532925f);
        *cos_t = cosf(r * 0.0174532925f);
    }
}

/**
 * @brief Raíz cuadrada entera exacta: floor(sqrt(v)) para v >= 0.
 *
 * @param[in] v Valor del que se quiere la raíz cuadrada.
 * @return La mayor raíz cuadrada entera cuyo cuadrado no supera @p v.
 */
static int32_t gc9a01_Isqrt(int64_t v)
{
    /* sqrtf: la FPU del Cortex-M4 es de precisión simple (double se emularía).
     * Para v < 2^31 el error de sqrtf es < 1, y los bucles lo corrigen. */
    int32_t r = (int32_t)sqrtf((float)v);

    /* Corrige el posible error de redondeo de la raíz en coma flotante. */
    while (((int64_t)r * r) > v) { r--; }
    while (((int64_t)(r + 1) * (r + 1)) <= v) { r++; }

    return r;
}

/**
 * @brief Normaliza el par de ángulos de un arco.
 *
 * @details Devuelve el ángulo inicial normalizado a [0,360) y el barrido en
 *          sentido horario. Si los ángulos normalizados coinciden pero los
 *          originales no (caso start=0, end=360, o start=90, end=450), el
 *          barrido es de 360°: el arco completo.
 *
 * @param[in]  start Ángulo inicial en grados.
 * @param[in]  end   Ángulo final en grados.
 * @param[out] a0    Ángulo inicial normalizado en grados.
 * @param[out] sweep Barrido angular en grados, en sentido horario.
 */
static void gc9a01_ArcAngles(float start, float end, float* a0, float* sweep)
{
    float s = fmodf(start, 360.0f);
    float e = fmodf(end, 360.0f);

    if (s < 0.0f) { s += 360.0f; }
    if (e < 0.0f) { e += 360.0f; }

    *sweep = e - s;
    if (*sweep < 0.0f) { *sweep += 360.0f; }
    if ((*sweep <= 0.001f) && (fabsf(start - end) > 0.001f)) { *sweep = 360.0f; }

    *a0 = s;
}

/**
 * @brief Tolerancia (en píxeles) de los tests de los semiplanos que delimitan un arco.
 *
 * @details El valor de cA*dy - sA*x es la distancia con signo al rayo, así que
 *          una tolerancia de milésimas de píxel absorbe el error de redondeo de
 *          sinf()/cosf() sin desplazar de forma apreciable el borde del sector.
 */
#define GC9A01_ARC_EPS  1e-3f

/**
 * @brief Rellena el sector anular (banda de radios) comprendido entre los ángulos
 *        @p a0 y @p a0 + @p sweep.
 *
 * @details Recorre el sector fila a fila. Para cada fila calcula:
 *          -# el rango radial: los píxeles cuyo cuadrado de distancia al centro
 *             está en [r_in²-r_in, r_out²+r_out), es decir, entre los radios
 *             r_in-0.5 y r_out+0.5. Con r_in == r_out la banda resultante es de
 *             un píxel de ancho, que es lo que se usa para trazar las curvas
 *             de un arco.
 *          -# el rango angular: la intersección de los dos semiplanos que
 *             delimitan el sector, que se resuelve como una cota para X.
 *
 *          El barrido angular se trocea en trozos de 180° como máximo, porque
 *          un sector de más de 180° no es convexo y no se puede describir con
 *          dos semiplanos: la unión de dos sectores convexos consecutivos
 *          cubre el mismo barrido.
 *
 * @param[in] cx     Columna del centro del arco.
 * @param[in] cy     Fila del centro del arco.
 * @param[in] r_out  Radio exterior de la banda.
 * @param[in] r_in   Radio interior de la banda.
 * @param[in] a0     Ángulo inicial en grados (0° = derecha, sentido horario).
 * @param[in] sweep  Barrido angular en grados, en sentido horario.
 * @param[in] color  Color de relleno en formato RGB565.
 * @return GC9A01_Status_t Estado de la operación.
 */
static GC9A01_Status_t gc9a01_FillArcBand(int32_t cx, int32_t cy,
                                           int32_t r_out, int32_t r_in,
                                           float a0, float sweep,
                                           uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int64_t         hi2, lo2;
    float           a   = a0;
    int32_t         dy;

    if (r_in < 0) { r_in = 0; }

    hi2 = ((int64_t)r_out * r_out) + r_out; /* d² < hi2  → radio < r_out+0.5 */
    lo2 = ((int64_t)r_in  * r_in)  - r_in;  /* d² >= lo2 → radio >= r_in-0.5 */

    while ((sweep > 0.001f) && (status == GC9A01_OK))
    {
        float   chunk = (sweep > 180.0f) ? 180.0f : sweep; /* trozo convexo del sector */
        float   sA, cA, sB, cB;

        gc9a01_ArcSinCos(a, &sA, &cA);
        gc9a01_ArcSinCos(a + chunk, &sB, &cB);

        for (dy = -r_out; dy <= r_out; dy++)
        {
            int64_t rem  = hi2 - 1 - ((int64_t)dy * dy);   /* x² <= rem  → |x| <= x_max */
            int64_t need = lo2 - ((int64_t)dy * dy);         /* x² >= need → |x| >= x_min */
            int32_t x_max, x_min;
            int32_t blo, bhi;
            bool    empty = false;

            if (rem < 0) { continue; }

            x_max = gc9a01_Isqrt(rem);
            x_min = (need > 0) ? (gc9a01_Isqrt(need - 1) + 1) : 0;
            if (x_min > x_max) { continue; }

            /* Cota angular: por defecto, toda la fila de la banda. */
            blo = -x_max;
            bhi =  x_max;

            /* Límite del rayo inicial: sin(φ-A) >= 0  →  cA*dy - sA*x >= -eps. */
            if (fabsf(sA) < 1e-6f)
            {
                if ((cA * (float)dy) < -GC9A01_ARC_EPS) { empty = true; }
            }
            else if (sA > 0.0f)
            {
                int32_t v = (int32_t)floorf((cA * (float)dy + GC9A01_ARC_EPS) / sA);
                if (v < bhi) { bhi = v; }
            }
            else
            {
                int32_t v = (int32_t)ceilf((cA * (float)dy + GC9A01_ARC_EPS) / sA);
                if (v > blo) { blo = v; }
            }

            /* Límite del rayo final: sin(φ-B) <= 0  →  sB*x - cB*dy >= -eps. */
            if (!empty)
            {
                if (fabsf(sB) < 1e-6f)
                {
                    if ((-cB * (float)dy) < -GC9A01_ARC_EPS) { empty = true; }
                }
                else if (sB > 0.0f)
                {
                    int32_t v = (int32_t)ceilf((cB * (float)dy - GC9A01_ARC_EPS) / sB);
                    if (v > blo) { blo = v; }
                }
                else
                {
                    int32_t v = (int32_t)floorf((cB * (float)dy - GC9A01_ARC_EPS) / sB);
                    if (v < bhi) { bhi = v; }
                }
            }

            if (empty || (blo > bhi)) { continue; }

            /* La banda radial deja un tramo por fila si el hueco interior no
             * llega a esa altura, o dos si la fila atraviesa el disco hueco.
             * Cada tramo se recorta contra la cota angular y se dibuja. */
            for (int32_t k = 0; k < 2; k++)
            {
                int32_t px0, px1;

                if (x_min == 0)
                {
                    /* Sin hueco interior: toda la fila es un único tramo. */
                    if (k != 0) { break; }
                    px0 = -x_max;
                    px1 =  x_max;
                }
                else
                {
                    px0 = (k == 0) ? -x_max : x_min;
                    px1 = (k == 0) ? -x_min : x_max;
                }

                {
                    int32_t sx0 = (px0 > blo) ? px0 : blo;
                    int32_t sx1 = (px1 < bhi) ? px1 : bhi;

                    if (sx0 > sx1) { continue; }

                    status = gc9a01_DrawHSpanClipped(cx + sx0, cx + sx1, cy + dy, color);
                    if (status != GC9A01_OK) { return status; }
                }
            }
        }

        a     += chunk;
        sweep -= chunk;
    }

    return status;
}

/**
 * @brief Dibuja el radio recto (la "raya" que une el centro con el borde) de un
 *        sector anular, en el ángulo indicado.
 *
 * @details Recorre la arista por su eje dominante (columnas si la arista es más
 *          horizontal que vertical, filas en caso contrario) y calcula en cada
 *          paso la coordenada exacta sobre la semirrecta. Así la arista queda
 *          alineada con la circunferencia en sus dos extremos, cosa que no
 *          ocurre con un Bresenham sobre las coordenadas redondeadas de los
 *          extremos.
 *
 *          En el recorrido por columnas los píxeles que caen en la misma fila se
 *          agrupan en un único tramo horizontal, lo que reduce el número de
 *          transacciones SPI.
 *
 * @param[in] cx     Columna del centro del arco.
 * @param[in] cy     Fila del centro del arco.
 * @param[in] r_in   Radio interior (origen de la raya).
 * @param[in] r_out  Radio exterior (fin de la raya).
 * @param[in] ang    Ángulo de la raya en grados (0° = derecha, sentido horario).
 * @param[in] color  Color de la raya en formato RGB565.
 * @return GC9A01_Status_t Estado de la operación.
 */
static GC9A01_Status_t gc9a01_DrawArcRadius(int32_t cx, int32_t cy,
                                            int32_t r_in, int32_t r_out,
                                            float ang, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    float           s, c;
    int32_t         i, from, to;

    gc9a01_ArcSinCos(ang, &s, &c);

    if (fabsf(c) >= fabsf(s))
    {
        /* Arista más horizontal que vertical: se recorre por columnas agrupando
         * las que caen en la misma fila. */
        from = cx + (int32_t)lroundf((float)r_in  * c);
        to   = cx + (int32_t)lroundf((float)r_out * c);
        if (from > to) { int32_t tmp = from; from = to; to = tmp; }

        {
            int32_t run_x0 = 0, run_y = 0;
            bool    run = false;

            for (i = from; (i <= to) && (status == GC9A01_OK); i++)
            {
                int32_t y = cy + (int32_t)lroundf((float)(i - cx) * s / c);

                if (run && (y == run_y)) { continue; }  /* se alarga el tramo */

                if (run)  /* se cierra el tramo anterior */
                {
                    /* Recorte en int32_t: el cast a int16_t de DrawFastHLine desbordaría. */
                    status = gc9a01_DrawHSpanClipped(run_x0, i - 1, run_y, color);
                    if (status != GC9A01_OK) { return status; }
                }
                run_x0 = i;
                run_y  = y;
                run    = true;
            }

            if (run && (status == GC9A01_OK))
            {
                status = gc9a01_DrawHSpanClipped(run_x0, to, run_y, color);
            }
        }
    }
    else
    {
        /* Arista más vertical que horizontal: se recorre por filas. */
        from = cy + (int32_t)lroundf((float)r_in  * s);
        to   = cy + (int32_t)lroundf((float)r_out * s);
        if (from > to) { int32_t tmp = from; from = to; to = tmp; }

        for (i = from; (i <= to) && (status == GC9A01_OK); i++)
        {
            int32_t x = cx + (int32_t)lroundf((float)(i - cy) * c / s);
            /* Recorte explícito en int32_t: el cast a int16_t truncaría y
             * GC9A01_WritePixel() no podría detectar el desbordamiento. */
            if ((x < 0) || (x >= (int32_t)GC9A01_Width) || (i < 0) || (i >= (int32_t)GC9A01_Height)) { continue; }
            status = GC9A01_WritePixel((int16_t)x, (int16_t)i, color);
        }
    }

    return status;
}

// ============================================================================
// FUNCIONES PÚBLICAS
// ============================================================================

/**
 * @brief Inicializa el módulo GC9A01.
 *
 * Valida la configuración del SPI, hace el reset por hardware, envía la secuencia
 * de inicialización y deja la pantalla encendida en GC9A01_Orientation_Portrait_1.
 *
 * @param hspi Handle del SPI ya inicializado por CubeMX.
 * @param CS_GPIOx Puntero al puerto GPIO del pin CS.
 * @param CS_Pin Número de pin del pin CS.
 * @param DC_GPIOx Puntero al puerto GPIO del pin DC.
 * @param DC_Pin Número de pin del pin DC.
 * @param RST_GPIOx Puntero al puerto GPIO del pin RST.
 * @param RST_Pin Número de pin del pin RST.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_Init(SPI_HandleTypeDef* hspi,
                             GPIO_TypeDef* CS_GPIOx, uint16_t CS_Pin,
                             GPIO_TypeDef* DC_GPIOx, uint16_t DC_Pin,
                             GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin)
{
    GC9A01_Status_t status;

    if (hspi == NULL || CS_GPIOx == NULL || CS_Pin == 0U ||
        DC_GPIOx == NULL || DC_Pin == 0U || RST_GPIOx == NULL || RST_Pin == 0U)
    {
        return GC9A01_INVALID_PARAM;
    }

    if (hspi->Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return GC9A01_INVALID_PARAM;
    }
    if (hspi->Init.FirstBit != SPI_FIRSTBIT_MSB)
    {
        return GC9A01_INVALID_PARAM;
    }
    if (!(((hspi->Init.CLKPolarity == SPI_POLARITY_LOW)  && (hspi->Init.CLKPhase == SPI_PHASE_1EDGE)) ||
          ((hspi->Init.CLKPolarity == SPI_POLARITY_HIGH) && (hspi->Init.CLKPhase == SPI_PHASE_2EDGE))))
    {
        return GC9A01_INVALID_PARAM;
    }

    GC9A01_hspi          = hspi;
    GC9A01_CS_GPIO_Port  = CS_GPIOx;
    GC9A01_CS_Pin        = CS_Pin;
    GC9A01_DC_GPIO_Port  = DC_GPIOx;
    GC9A01_DC_Pin        = DC_Pin;
    GC9A01_RST_GPIO_Port = RST_GPIOx;
    GC9A01_RST_Pin       = RST_Pin;
    GC9A01_Initialized   = 0U;

    HAL_GPIO_WritePin(GC9A01_CS_GPIO_Port, GC9A01_CS_Pin, GPIO_PIN_SET);

    /* Reset físico (mismos tiempos que Arduino_GC9A01::tftInit) */
    HAL_GPIO_WritePin(GC9A01_RST_GPIO_Port, GC9A01_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(GC9A01_RST_DELAY);
    HAL_GPIO_WritePin(GC9A01_RST_GPIO_Port, GC9A01_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(GC9A01_RST_DELAY);
    HAL_GPIO_WritePin(GC9A01_RST_GPIO_Port, GC9A01_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(GC9A01_RST_DELAY);

    status = gc9a01_RunInitSequence();
    if (status != GC9A01_OK) { return status; }

    /* GC9A01_InvertDisplay() y GC9A01_Rotate() exigen el módulo inicializado; se marca
     * antes y se revierte si alguna falla, para no dejar el driver medio configurado. */
    GC9A01_Initialized = 1U;

    status = GC9A01_InvertDisplay(false);
    if (status != GC9A01_OK) { GC9A01_Initialized = 0U; return status; }

    /* La secuencia no incluye MADCTL: sin esto el orden de color queda en RGB y
     * los colores rojo/azul salen intercambiados (el panel es BGR). */
    status = GC9A01_Rotate(GC9A01_Orientation_Portrait_1);
    if (status != GC9A01_OK) { GC9A01_Initialized = 0U; return status; }

    return GC9A01_OK;
}

/**
 * @brief Desinicializa el módulo GC9A01, apagando la pantalla y liberando la configuración almacenada.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DeInit(void)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = GC9A01_DisplayOff();

    GC9A01_hspi          = NULL;
    GC9A01_CS_GPIO_Port  = NULL;
    GC9A01_CS_Pin        = 0U;
    GC9A01_DC_GPIO_Port  = NULL;
    GC9A01_DC_Pin        = 0U;
    GC9A01_RST_GPIO_Port = NULL;
    GC9A01_RST_Pin       = 0U;
    GC9A01_Initialized   = 0U;

    return status;
}

/**
 * @brief Devuelve el ancho lógico activo, ya intercambiado según la rotación.
 *
 * @details El código de aplicación no debe usar GC9A01_WIDTH/GC9A01_HEIGHT directamente:
 *          esas constantes son la geometría del panel en Portrait, y quedan invertidas
 *          en cuanto se llama a GC9A01_Rotate() con una orientación Landscape.
 */
uint16_t GC9A01_GetWidth(void)  { return GC9A01_Width; }

/**
 * @brief Devuelve el alto lógico activo, ya intercambiado según la rotación.
 */
uint16_t GC9A01_GetHeight(void) { return GC9A01_Height; }

/**
 * @brief Indica si un píxel cae dentro del área visible (circular) del panel.
 *
 * @details (x - 119.5)² + (y - 119.5)² ≤ 120², multiplicado por 4 para quedarse en
 *          enteros: (2x - 239)² + (2y - 239)² ≤ 240². El rechazo por rectángulo previo
 *          acota los términos y evita desbordar int32_t. No depende de la rotación:
 *          el círculo está centrado en un panel cuadrado.
 */
bool GC9A01_IsVisible(int16_t x, int16_t y)
{
    if ((x < 0) || (y < 0) || (x >= (int16_t)GC9A01_WIDTH) || (y >= (int16_t)GC9A01_HEIGHT))
    {
        return false;
    }

    int32_t dx = (2 * (int32_t)x) - ((int32_t)GC9A01_WIDTH  - 1);
    int32_t dy = (2 * (int32_t)y) - ((int32_t)GC9A01_HEIGHT - 1);

    return ((dx * dx) + (dy * dy)) <= ((int32_t)GC9A01_WIDTH * (int32_t)GC9A01_WIDTH);
}

/**
 * @brief Rota la pantalla.
 *
 * @details El panel es cuadrado (240x240) y sin offset de GRAM, así que el ancho/alto
 *          lógicos no cambian; solo se reescribe MADCTL y se invalida la caché de ventana.
 *
 * @param[in] orientation Orientación deseada (GC9A01_Orientation_t, en pasos de 90°).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_Rotate(GC9A01_Orientation_t orientation)
{
    GC9A01_Status_t status;
    uint8_t madctl;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    switch (orientation)
    {
    case GC9A01_Orientation_Portrait_1:
        madctl = GC9A01_MADCTL_BGR;                                         /* 0x08 */
        break;
    case GC9A01_Orientation_Landscape_1:
        madctl = GC9A01_MADCTL_MX | GC9A01_MADCTL_MV | GC9A01_MADCTL_BGR;   /* 0x68 */
        break;
    case GC9A01_Orientation_Portrait_2:
        madctl = GC9A01_MADCTL_MY | GC9A01_MADCTL_MX | GC9A01_MADCTL_BGR;   /* 0xC8 */
        break;
    case GC9A01_Orientation_Landscape_2:
        madctl = GC9A01_MADCTL_MY | GC9A01_MADCTL_MV | GC9A01_MADCTL_BGR;   /* 0xA8 */
        break;
    default:
        return GC9A01_INVALID_PARAM;
    }

    status = gc9a01_WriteCmdData8(GC9A01_CMD_MADCTL, madctl);
    if (status != GC9A01_OK) { return status; }

    /* Forzar reenvío de la ventana de direccionamiento tras el cambio de orientación */
    GC9A01_CurrentX = 0xFFFFU;
    GC9A01_CurrentY = 0xFFFFU;
    GC9A01_CurrentW = 0U;
    GC9A01_CurrentH = 0U;

    return GC9A01_OK;
}

/**
 * @brief Activa o desactiva la inversión de color de la pantalla.
 *
 * @param invert true para invertir los colores, false para restaurarlos.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_InvertDisplay(bool invert)
{
    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

#if (GC9A01_IPS != 0)
    /* En panel IPS la polaridad va al revés (ver GC9A01_IPS en GC9A01.h) */
    return gc9a01_SendCommand(invert ? GC9A01_CMD_INVOFF : GC9A01_CMD_INVON);
#else
    return gc9a01_SendCommand(invert ? GC9A01_CMD_INVON : GC9A01_CMD_INVOFF);
#endif
}

/**
 * @brief Enciende la pantalla: sale del modo Sleep (SLPOUT) y habilita la salida (DISPON).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DisplayOn(void)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = gc9a01_SendCommand(GC9A01_CMD_SLPOUT);
    if (status != GC9A01_OK) { return status; }

    HAL_Delay(GC9A01_SLPOUT_DELAY);

    return gc9a01_SendCommand(GC9A01_CMD_DISPON);
}

/**
 * @brief Apaga la pantalla: deshabilita la salida (DISPOFF) y entra en modo Sleep (SLPIN).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DisplayOff(void)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = gc9a01_SendCommand(GC9A01_CMD_DISPOFF);
    if (status != GC9A01_OK) { return status; }

    status = gc9a01_SendCommand(GC9A01_CMD_SLPIN);
    if (status != GC9A01_OK) { return status; }

    HAL_Delay(GC9A01_SLPIN_DELAY);

    return GC9A01_OK;
}

// ============================================================================
// FUNCIONES DE DIBUJO
// ============================================================================

/**
 * @brief Escribe un píxel de color, recortando contra los límites de la pantalla.
 *
 * @param x Columna del píxel.
 * @param y Fila del píxel.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si el píxel cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_WritePixel(int16_t x, int16_t y, uint16_t color)
{
    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((x < 0) || (x >= (int16_t)GC9A01_Width) || (y < 0) || (y >= (int16_t)GC9A01_Height))
    {
        return GC9A01_OK; /* Fuera de los límites: se descarta silenciosamente, igual que Arduino_GFX */
    }

    return gc9a01_WritePixelPreclipped(x, y, color);
}

/**
 * @brief Dibuja un píxel de color (alias de GC9A01_WritePixel, sin transacción separada
 *        ya que este driver no agrupa varias operaciones en una sola transacción SPI).
 *
 * @param x Columna del píxel.
 * @param y Fila del píxel.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawPixel(int16_t x, int16_t y, uint16_t color)
{
    return GC9A01_WritePixel(x, y, color);
}

/**
 * @brief Rellena toda la pantalla con un color (alias de GC9A01_WriteFilledRectangle
 *        sobre el área completa, equivalente a Arduino_GFX::fillScreen()).
 *
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_FillScreen(uint16_t color)
{
    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    return GC9A01_WriteFilledRectangle(0, 0, (int16_t)GC9A01_Width, (int16_t)GC9A01_Height, color);
}

/**
 * @brief Dibuja una línea entre dos puntos (ambos extremos incluidos), recortando
 *        contra los límites de la pantalla.
 *
 * @details Las líneas horizontales y verticales se delegan en GC9A01_DrawFastHLine() /
 *          GC9A01_DrawFastVLine() (una sola ventana y ráfaga SPI); el resto se dibuja
 *          píxel a píxel con Bresenham.
 *
 * @param x0 Columna del punto inicial.
 * @param y0 Fila del punto inicial.
 * @param x1 Columna del punto final.
 * @param y1 Fila del punto final.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si la línea cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color)
{
    int16_t tmp;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if (x0 == x1)
    {
        if (y0 > y1) { tmp = y0; y0 = y1; y1 = tmp; }
        /* Recortar antes de restar: y1 - y0 + 1 desborda int16_t con extremos muy separados */
        if (y0 < 0) { y0 = 0; }
        if (y1 >= (int16_t)GC9A01_Height) { y1 = (int16_t)GC9A01_Height - 1; }
        if (y0 > y1) { return GC9A01_OK; }
        return GC9A01_DrawFastVLine(x0, y0, (int16_t)(y1 - y0 + 1), color);
    }
    else if (y0 == y1)
    {
        if (x0 > x1) { tmp = x0; x0 = x1; x1 = tmp; }
        /* Recortar antes de restar: x1 - x0 + 1 desborda int16_t con extremos muy separados */
        if (x0 < 0) { x0 = 0; }
        if (x1 >= (int16_t)GC9A01_Width) { x1 = (int16_t)GC9A01_Width - 1; }
        if (x0 > x1) { return GC9A01_OK; }
        return GC9A01_DrawFastHLine(x0, y0, (int16_t)(x1 - x0 + 1), color);
    }

    return gc9a01_DrawSlashLine(x0, y0, x1, y1, color);
}

/**
 * @brief Dibuja una línea vertical, recortando contra los límites de la pantalla.
 *
 * @param x Columna de la línea.
 * @param y Fila superior de la línea (con h negativo, fila inferior).
 * @param h Alto de la línea en píxeles; si es negativo, la línea crece hacia arriba desde y.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si la línea cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_DrawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((x < 0) || (x >= (int16_t)GC9A01_Width) || (h == 0))
    {
        return GC9A01_OK;
    }

    if (h < 0) { y += h + 1; h = -h; }
    if (y < 0) { h += y; y = 0; }
    if ((y + h) > (int16_t)GC9A01_Height) { h = (int16_t)GC9A01_Height - y; }
    if (h <= 0)
    {
        return GC9A01_OK;
    }

    status = gc9a01_WriteAddrWindow((uint16_t)x, (uint16_t)y, 1U, (uint16_t)h);
    return (status == GC9A01_OK) ? gc9a01_FillColor(color, (uint32_t)h) : status;
}

/**
 * @brief Dibuja una línea horizontal, recortando contra los límites de la pantalla.
 *
 * @param x Columna izquierda de la línea (con w negativo, columna derecha).
 * @param y Fila de la línea.
 * @param w Ancho de la línea en píxeles; si es negativo, la línea crece hacia la izquierda desde x.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si la línea cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_DrawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((y < 0) || (y >= (int16_t)GC9A01_Height) || (w == 0))
    {
        return GC9A01_OK;
    }

    if (w < 0) { x += w + 1; w = -w; }
    if (x < 0) { w += x; x = 0; }
    if ((x + w) > (int16_t)GC9A01_Width) { w = (int16_t)GC9A01_Width - x; }
    if (w <= 0)
    {
        return GC9A01_OK;
    }

    status = gc9a01_WriteAddrWindow((uint16_t)x, (uint16_t)y, (uint16_t)w, 1U);
    return (status == GC9A01_OK) ? gc9a01_FillColor(color, (uint32_t)w) : status;
}

/**
 * @brief Dibuja un rectángulo sin relleno (equivalente a Arduino_GFX::drawRect()).
 *
 * @param x Columna de la esquina superior izquierda.
 * @param y Fila de la esquina superior izquierda.
 * @param w Ancho del rectángulo.
 * @param h Alto del rectángulo.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = GC9A01_DrawFastHLine(x, y, w, color);
    status = (status == GC9A01_OK) ? GC9A01_DrawFastHLine(x, y + h - 1, w, color) : status;
    status = (status == GC9A01_OK) ? GC9A01_DrawFastVLine(x, y, h, color) : status;
    status = (status == GC9A01_OK) ? GC9A01_DrawFastVLine(x + w - 1, y, h, color) : status;

    return status;
}

/**
 * @brief Rellena un rectángulo con un color, recortando contra los límites de la pantalla.
 *
 * @details Traducción de Arduino_GFX::writeFillRect(): acepta w/h negativos (se normalizan
 *          moviendo la esquina) y descarta rectángulos completamente fuera de pantalla.
 *
 * @param x Columna de la primera esquina.
 * @param y Fila de la primera esquina.
 * @param w Ancho del rectángulo (negativo = hacia la izquierda de la esquina).
 * @param h Alto del rectángulo (negativo = hacia arriba de la esquina).
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_WriteFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color)
{
    GC9A01_Status_t status;
    int16_t maxX, maxY, x2, y2;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((w == 0) || (h == 0))
    {
        return GC9A01_OK;
    }

    if (w < 0) { x += w + 1; w = -w; }
    if (h < 0) { y += h + 1; h = -h; }

    maxX = (int16_t)GC9A01_Width - 1;
    maxY = (int16_t)GC9A01_Height - 1;
    x2 = x + w - 1;
    y2 = y + h - 1;

    if ((x > maxX) || (y > maxY) || (x2 < 0) || (y2 < 0))
    {
        return GC9A01_OK; /* Totalmente fuera de los límites */
    }

    if (x < 0) { x = 0; w = x2 + 1; }
    if (y < 0) { y = 0; h = y2 + 1; }
    if (x2 > maxX) { w = maxX - x + 1; }
    if (y2 > maxY) { h = maxY - y + 1; }

    status = gc9a01_WriteAddrWindow((uint16_t)x, (uint16_t)y, (uint16_t)w, (uint16_t)h);
    return (status == GC9A01_OK) ? gc9a01_FillColor(color, (uint32_t)w * (uint32_t)h) : status;
}

/**
 * @brief Dibuja (rellena) un rectángulo con un color (alias de GC9A01_WriteFilledRectangle).
 *
 * @param x Columna de la primera esquina.
 * @param y Fila de la primera esquina.
 * @param w Ancho del rectángulo.
 * @param h Alto del rectángulo.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color)
{
    return GC9A01_WriteFilledRectangle(x, y, w, h, color);
}

/**
 * @brief Dibuja un rectángulo de esquinas redondeadas sin relleno, combinando los lados rectos
 *        con cuatro cuadrantes de círculo en las esquinas (equivalente a Arduino_GFX::drawRoundRect()).
 *
 * @param x0 Columna de la esquina superior izquierda.
 * @param y0 Fila de la esquina superior izquierda.
 * @param w Ancho del rectángulo.
 * @param h Alto del rectángulo.
 * @param radius Radio de las esquinas (se recorta a la mitad del lado menor).
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color)
{
    GC9A01_Status_t status;
    int16_t max_radius;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    max_radius = ((w < h) ? w : h) / 2;
    if (radius > max_radius) { radius = max_radius; }

    status = GC9A01_DrawFastHLine(x0 + radius, y0, w - 2 * radius, color);
    status = (status == GC9A01_OK) ? GC9A01_DrawFastHLine(x0 + radius, y0 + h - 1, w - 2 * radius, color) : status;
    status = (status == GC9A01_OK) ? GC9A01_DrawFastVLine(x0, y0 + radius, h - 2 * radius, color) : status;
    status = (status == GC9A01_OK) ? GC9A01_DrawFastVLine(x0 + w - 1, y0 + radius, h - 2 * radius, color) : status;

    status = (status == GC9A01_OK) ? gc9a01_DrawCircleHelper(x0 + radius, y0 + radius, radius, 1, color) : status;
    status = (status == GC9A01_OK) ? gc9a01_DrawCircleHelper(x0 + w - radius - 1, y0 + radius, radius, 2, color) : status;
    status = (status == GC9A01_OK) ? gc9a01_DrawCircleHelper(x0 + w - radius - 1, y0 + h - radius - 1, radius, 4, color) : status;
    status = (status == GC9A01_OK) ? gc9a01_DrawCircleHelper(x0 + radius, y0 + h - radius - 1, radius, 8, color) : status;

    return status;
}

/**
 * @brief Dibuja (rellena) un rectángulo de esquinas redondeadas, combinando un rectángulo central
 *        con dos cuadrantes de círculo relleno por lado (equivalente a Arduino_GFX::fillRoundRect()).
 *
 * @param x0 Columna de la esquina superior izquierda.
 * @param y0 Fila de la esquina superior izquierda.
 * @param w Ancho del rectángulo.
 * @param h Alto del rectángulo.
 * @param radius Radio de las esquinas (se recorta a la mitad del lado menor).
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawFilledRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color)
{
    GC9A01_Status_t status;
    int16_t max_radius;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    max_radius = ((w < h) ? w : h) / 2;
    if (radius > max_radius) { radius = max_radius; }

    status = GC9A01_WriteFilledRectangle(x0 + radius, y0, w - 2 * radius, h, color);
    status = (status == GC9A01_OK) ? gc9a01_FillCircleHelper(x0 + w - radius - 1, y0 + radius, radius, 1, h - 2 * radius - 1, color) : status;
    status = (status == GC9A01_OK) ? gc9a01_FillCircleHelper(x0 + radius, y0 + radius, radius, 2, h - 2 * radius - 1, color) : status;

    return status;
}

/**
 * @brief Dibuja un triángulo sin relleno trazando sus tres lados
 *        (equivalente a Arduino_GFX::drawTriangle()).
 *
 * @param x0 Columna del vértice 0.
 * @param y0 Fila del vértice 0.
 * @param x1 Columna del vértice 1.
 * @param y1 Fila del vértice 1.
 * @param x2 Columna del vértice 2.
 * @param y2 Fila del vértice 2.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    status = GC9A01_DrawLine(x0, y0, x1, y1, color);
    status = (status == GC9A01_OK) ? GC9A01_DrawLine(x1, y1, x2, y2, color) : status;
    status = (status == GC9A01_OK) ? GC9A01_DrawLine(x2, y2, x0, y0, color) : status;

    return status;
}

/**
 * @brief Dibuja un triángulo relleno mediante barrido de líneas horizontales
 *        (equivalente a Arduino_GFX::fillTriangle()).
 *
 * @param x0 Columna del vértice 0.
 * @param y0 Fila del vértice 0.
 * @param x1 Columna del vértice 1.
 * @param y1 Fila del vértice 1.
 * @param x2 Columna del vértice 2.
 * @param y2 Fila del vértice 2.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawFilledTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int16_t a, b, tmp;
    /* y y los dx/dy en 32 bits: con vértices en los extremos de int16_t, x1 - x0
     * desborda 16 bits, e y = INT16_MAX haría que y++ diera la vuelta sin terminar. */
    int32_t y, last, yEnd;
    int32_t dx01, dy01, dx02, dy02, dx12, dy12;
    int32_t sa, sb;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    /* Ordenar los vértices por Y (y2 >= y1 >= y0) */
    if (y0 > y1) { tmp = y0; y0 = y1; y1 = tmp; tmp = x0; x0 = x1; x1 = tmp; }
    if (y1 > y2) { tmp = y2; y2 = y1; y1 = tmp; tmp = x2; x2 = x1; x1 = tmp; }
    if (y0 > y1) { tmp = y0; y0 = y1; y1 = tmp; tmp = x0; x0 = x1; x1 = tmp; }

    if (y0 == y2)
    {
        /* Triángulo degenerado: los tres vértices están en la misma fila */
        a = b = x0;
        if (x1 < a) { a = x1; } else if (x1 > b) { b = x1; }
        if (x2 < a) { a = x2; } else if (x2 > b) { b = x2; }
        /* DrawLine recorta antes de restar: b - a + 1 desborda int16_t con extremos muy separados */
        return GC9A01_DrawLine(a, y0, b, y0, color);
    }

    dx01 = x1 - x0;
    dy01 = y1 - y0;
    dx02 = x2 - x0;
    dy02 = y2 - y0;
    dx12 = x2 - x1;
    dy12 = y2 - y1;
    sa = 0;
    sb = 0;

    /* Las filas por debajo de la pantalla no se recorren: nada de ellas es visible */
    yEnd = (y2 < (int16_t)GC9A01_Height) ? y2 : ((int16_t)GC9A01_Height - 1);

    /* Mitad superior del triángulo: segmentos 0-1 y 0-2 */
    last = (y1 == y2) ? y1 : (y1 - 1);
    if (last > yEnd) { last = yEnd; }

    /* ponytail: recorre también las filas por encima de la pantalla (DrawLine las
     * descarta), y sa/sb solo desbordan si |dx|·|dy| > 2^31 (vértices en los extremos
     * de int16_t en ambos ejes); arrancar en la fila 0 si eso llega a importar. */
    for (y = y0; (y <= last) && (status == GC9A01_OK); y++)
    {
        a = (int16_t)(x0 + sa / dy01);
        b = (int16_t)(x0 + sb / dy02);
        sa += dx01;
        sb += dx02;
        status = GC9A01_DrawLine(a, (int16_t)y, b, (int16_t)y, color);
    }

    /* Mitad inferior del triángulo: segmentos 1-2 y 0-2 */
    sa = dx12 * (y - y1);
    sb = dx02 * (y - y0);
    for (; (y <= yEnd) && (status == GC9A01_OK); y++)
    {
        a = (int16_t)(x1 + sa / dy12);
        b = (int16_t)(x0 + sb / dy02);
        sa += dx12;
        sb += dx02;
        status = GC9A01_DrawLine(a, (int16_t)y, b, (int16_t)y, color);
    }

    return status;
}

/**
 * @brief Dibuja el contorno de una elipse mediante el algoritmo de punto medio de Zingl.
 *
 * @details Traza la elipse de semiejes @p rx y @p ry centrada en (@p x0, @p y0) aprovechando
 *          la simetría de la figura: en cada paso se dibujan los cuatro puntos simétricos
 *          (los dos extremos superiores y los dos inferiores), por lo que el número de
 *          iteraciones es la mitad del número de píxeles del contorno.
 *
 *          Es el mismo algoritmo (variante entera de Zingl) que usa ILI9341_DrawEllipse(),
 *          de modo que ambas librerías dibujan la elipse con idéntica geometría.
 *
 *          Los píxeles que caen fuera de la pantalla se descartan silenciosamente
 *          (GC9A01_WritePixelClipped()), igual que en el resto de primitivas del driver.
 *          Los casos degenerados (rx == 0 o ry == 0) se delegan en GC9A01_DrawFilledEllipse():
 *          una elipse degenerada es una línea, idéntica con contorno o rellena.
 *
 *          El término de error se calcula en 64 bits: en 32 bits desbordaría (comportamiento
 *          indefinido) a partir de semiejes de ~287 px, dentro del rango int16_t aceptado.
 *
 * @param x0 Columna del centro.
 * @param y0 Fila del centro.
 * @param rx Semieje horizontal en píxeles (no negativo).
 * @param ry Semieje vertical en píxeles (no negativo).
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int32_t xa, xb, ya, yb;
    int64_t a, b, b1;
    int64_t dx, dy, err, e2;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }
    if ((rx < 0) || (ry < 0))
    {
        return GC9A01_INVALID_PARAM;
    }

    /* Casos degenerados: la elipse es una línea, idéntica con contorno o rellena. */
    if ((rx == 0) || (ry == 0))
    {
        return GC9A01_DrawFilledEllipse(x0, y0, rx, ry, color);
    }

    xa = (int32_t)x0 - (int32_t)rx;
    xb = (int32_t)x0 + (int32_t)rx;
    ya = (int32_t)y0 - (int32_t)ry;
    yb = (int32_t)y0 + (int32_t)ry;

    a  = xb - xa;
    b  = yb - ya;
    b1 = b & 1;

    dx  = 4 * (1 - a) * b * b;
    dy  = 4 * (b1 + 1) * a * a;
    err = dx + dy + b1 * a * a;

    ya += (int32_t)((b + 1) / 2);
    yb  = ya - (int32_t)b1;
    a  *= 8 * a;
    b1  = 8 * b * b;

    do
    {
        status = gc9a01_WritePixelClipped(xb, ya, color);
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xa, ya, color) : status;
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xa, yb, color) : status;
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xb, yb, color) : status;
        if (status != GC9A01_OK) { return status; }

        e2 = 2 * err;
        if (e2 <= dy) { ya++; yb--; dy += a; err += dy; }
        if (e2 >= dx || 2 * err > dy) { xa++; xb--; dx += b1; err += dx; }
    } while (xa <= xb);

    /* Remate de puntas para elipses muy achatadas (a == 0 en algún eje). */
    while (ya - yb < b)
    {
        status = gc9a01_WritePixelClipped(xa - 1, ya, color);
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xb + 1, ya, color) : status;
        ya++;
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xa - 1, yb, color) : status;
        status = (status == GC9A01_OK) ? gc9a01_WritePixelClipped(xb + 1, yb, color) : status;
        yb--;
        if (status != GC9A01_OK) { return status; }
    }

    return GC9A01_OK;
}

/**
 * @brief Dibuja una elipse rellena de color.
 *
 * @details Recorre la elipse con el mismo algoritmo de punto medio de Zingl que
 *          GC9A01_DrawEllipse(), pero en lugar de graficar los cuatro puntos simétricos de
 *          cada paso, rellena cada fila visitada con un tramo horizontal completo.
 *
 *          Aprovecha la simetría de la figura para trazar solo un cuadrante: cada vez que el
 *          algoritmo llega a una fila nueva se rellenan las dos filas simétricas (ya y yb) con
 *          el intervalo de columnas (xa…xb). La primera visita a cada fila es la de tramo más
 *          ancho (xa solo crece), que es exactamente la extensión horizontal de la elipse en esa
 *          fila; los pasos posteriores que solo avanzan en x no vuelven a escribirla.
 *
 *          Cada fila se escribe con una única transacción SPI (ventana + ráfaga de datos),
 *          por lo que el coste es de 2 × ry + 1 transacciones, muy por debajo del de pintar
 *          píxel a píxel. Las filas visitadas son contiguas: el algoritmo avanza como
 *          máximo un paso por fila, así que no queda ninguna sin rellenar.
 *
 *          Los casos degenerados (rx == 0 o ry == 0) se recortan en 32 bits y se delegan en
 *          las líneas rápidas vertical/horizontal.
 *
 *          El término de error se calcula en 64 bits (ver GC9A01_DrawEllipse()).
 *
 * @param x0 Columna del centro.
 * @param y0 Fila del centro.
 * @param rx Semieje horizontal en píxeles (no negativo).
 * @param ry Semieje vertical en píxeles (no negativo).
 * @param color Color de relleno en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawFilledEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int32_t xa, xb, ya, yb;
    int64_t a, b, b1;
    int64_t dx, dy, err, e2;
    int32_t lastRow;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }
    if ((rx < 0) || (ry < 0))
    {
        return GC9A01_INVALID_PARAM;
    }

    /* Casos degenerados: la elipse se reduce a una línea. Se recorta en 32 bits antes de
     * convertir a int16_t para no perder píxeles visibles con semiejes grandes. */
    if (rx == 0)
    {
        int32_t yT = (int32_t)y0 - (int32_t)ry;
        int32_t yB = (int32_t)y0 + (int32_t)ry;

        if (yT < 0) { yT = 0; }
        if (yB > (int32_t)GC9A01_Height - 1) { yB = (int32_t)GC9A01_Height - 1; }
        if (yT > yB)
        {
            return GC9A01_OK; /* El tramo queda completamente fuera de pantalla */
        }

        return GC9A01_DrawFastVLine(x0, (int16_t)yT, (int16_t)(yB - yT + 1), color);
    }
    if (ry == 0)
    {
        return gc9a01_DrawHSpanClipped((int32_t)x0 - (int32_t)rx,
                                       (int32_t)x0 + (int32_t)rx,
                                       (int32_t)y0, color);
    }

    xa = (int32_t)x0 - (int32_t)rx;
    xb = (int32_t)x0 + (int32_t)rx;
    ya = (int32_t)y0 - (int32_t)ry;
    yb = (int32_t)y0 + (int32_t)ry;

    a  = xb - xa;
    b  = yb - ya;
    b1 = b & 1;

    dx  = 4 * (1 - a) * b * b;
    dy  = 4 * (b1 + 1) * a * a;
    err = dx + dy + b1 * a * a;

    ya += (int32_t)((b + 1) / 2);
    yb  = ya - (int32_t)b1;
    a  *= 8 * a;
    b1  = 8 * b * b;

    lastRow = ya - 1;
    do
    {
        /* Solo la primera visita a cada fila: es la de tramo más ancho (xa solo crece). */
        if (ya != lastRow)
        {
            lastRow = ya;
            status = gc9a01_DrawHSpanClipped(xa, xb, ya, color);
            if ((status == GC9A01_OK) && (yb != ya))
            {
                status = gc9a01_DrawHSpanClipped(xa, xb, yb, color);
            }
            if (status != GC9A01_OK) { return status; }
        }

        e2 = 2 * err;
        if (e2 <= dy) { ya++; yb--; dy += a; err += dy; }
        if (e2 >= dx || 2 * err > dy) { xa++; xb--; dx += b1; err += dx; }
    } while (xa <= xb);

    /* Remate de puntas para elipses muy achatadas (a == 0 en algún eje). */
    while (ya - yb < b)
    {
        ya++;
        yb--;
        status = gc9a01_DrawHSpanClipped(xa - 1, xb + 1, ya, color);
        status = (status == GC9A01_OK) ? gc9a01_DrawHSpanClipped(xa - 1, xb + 1, yb, color) : status;
        if (status != GC9A01_OK) { return status; }
    }

    return GC9A01_OK;
}

/**
 * @brief Dibuja el contorno de un círculo (caso rx == ry de GC9A01_DrawEllipse()).
 */
GC9A01_Status_t GC9A01_DrawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color)
{
    return GC9A01_DrawEllipse(x0, y0, r, r, color);
}

/**
 * @brief Dibuja un círculo relleno (caso rx == ry de GC9A01_DrawFilledEllipse()).
 */
GC9A01_Status_t GC9A01_DrawFilledCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color)
{
    return GC9A01_DrawFilledEllipse(x0, y0, r, r, color);
}

/**
 * @brief Dibuja el contorno de un arco (sector de anillo) entre dos ángulos.
 *
 * @details Traza las cuatro aristas que delimitan el sector: las dos curvas
 *          (exterior de radio @p r1 e interior de radio @p r2) y las dos rectas
 *          radiales en los ángulos inicial y final.
 *
 *          Los ángulos van en grados, con 0° en la derecha y creciendo en sentido
 *          horario (hacia abajo).
 *
 *          Si start == end (p. ej. 45° y 45°) el sector degenera y solo se
 *          traza la arista radial. Si start y end coinciden tras normalizar pero
 *          difieren en los valores originales (p. ej. 0° y 360°), el barrido es
 *          completo y se dibuja el anillo entero (solo las dos
 *          curvas, sin aristas radiales).
 *
 * @param x0 Columna del centro del arco.
 * @param y0 Fila del centro del arco.
 * @param r1 Radio exterior del arco.
 * @param r2 Radio interior del arco.
 * @param start Ángulo inicial en grados (0° = derecha, sentido horario).
 * @param end Ángulo final en grados.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color)
{
    GC9A01_Status_t status;
    float           a0, sweep;
    int16_t         tmp;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }
    if ((r1 < 0) || (r2 < 0))
    {
        return GC9A01_INVALID_PARAM;
    }

    /* r1 es el radio exterior y r2 el interior, como en el driver ILI9341. */
    if (r1 < r2) { tmp = r1; r1 = r2; r2 = tmp; }
    if (r1 < 1) { r1 = 1; }
    if (r2 < 1) { r2 = 1; }

    gc9a01_ArcAngles(start, end, &a0, &sweep);

    /* Curva exterior (banda de 1 px en el radio r1). */
    status = gc9a01_FillArcBand(x0, y0, r1, r1, a0, sweep, color);
    if (status != GC9A01_OK) { return status; }

    /* Curva interior (banda de 1 px en el radio r2). */
    status = gc9a01_FillArcBand(x0, y0, r2, r2, a0, sweep, color);
    if (status != GC9A01_OK) { return status; }

    /* Aristas rectas radiales en los dos extremos del barrido. El barrido
     * completo es un anillo cerrado: no tiene aristas radiales. */
    if (sweep < 359.999f)
    {
        status = gc9a01_DrawArcRadius(x0, y0, r2, r1, a0, color);
        if (status == GC9A01_OK)
        {
            status = gc9a01_DrawArcRadius(x0, y0, r2, r1, a0 + sweep, color);
        }
    }

    return status;
}

/**
 * @brief Dibuja un arco relleno (sector de anillo) entre dos ángulos.
 *
 * @details Rellena el sector completo, del radio @p r2 al @p r1, entre los
 *          ángulos inicial y final.
 *
 *          Si start == end (p. ej. 45° y 45°) el sector degenera y solo se
 *          rellena la arista radial. Si start y end coinciden tras normalizar
 *          pero difieren en los valores originales (p. ej. 0° y 360°), el
 *          barrido es completo y se rellena el anillo entero.
 *
 * @param x0 Columna del centro del arco.
 * @param y0 Fila del centro del arco.
 * @param r1 Radio exterior del arco.
 * @param r2 Radio interior del arco.
 * @param start Ángulo inicial en grados (0° = derecha, sentido horario).
 * @param end Ángulo final en grados.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawFilledArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color)
{
    float   a0, sweep;
    int16_t tmp;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }
    if ((r1 < 0) || (r2 < 0))
    {
        return GC9A01_INVALID_PARAM;
    }

    if (r1 < r2) { tmp = r1; r1 = r2; r2 = tmp; }
    if (r1 < 1) { r1 = 1; }
    if (r2 < 1) { r2 = 1; }

    gc9a01_ArcAngles(start, end, &a0, &sweep);

    /* Barrido nulo (start == end): el sector degenera en la arista radial
     * que une los radios interior y exterior, igual que en el driver ILI9341. */
    if (sweep <= 0.001f)
    {
        return gc9a01_DrawArcRadius(x0, y0, r2, r1, a0, color);
    }

    return gc9a01_FillArcBand(x0, y0, r1, r2, a0, sweep, color);
}

/**
 * @brief Dibuja un bitmap monocromo (1 bit por píxel) residente en memoria, usando el color
 *        indicado para los bits activos y descartando los bits inactivos (transparentes)
 *        (equivalente a Arduino_GFX::drawBitmap()).
 *
 * @param x Columna de la esquina superior izquierda.
 * @param y Fila de la esquina superior izquierda.
 * @param bitmap Arreglo de bytes con el bitmap monocromo (MSB primero, relleno a byte completo por fila).
 * @param w Ancho del bitmap en píxeles.
 * @param h Alto del bitmap en píxeles.
 * @param color Color en formato RGB565 para los bits activos.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DrawBitmap(int16_t x, int16_t y, const uint8_t bitmap[], int16_t w, int16_t h, uint16_t color)
{
    GC9A01_Status_t status = GC9A01_OK;
    int16_t byteWidth = (int16_t)((w + 7) / 8); /* Relleno de fila a byte completo */
    uint8_t byte = 0;
    int16_t i, j;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    for (j = 0; (j < h) && (status == GC9A01_OK); j++, y++)
    {
        for (i = 0; (i < w) && (status == GC9A01_OK); i++)
        {
            if (i & 7)
            {
                byte <<= 1;
            }
            else
            {
                byte = bitmap[(j * byteWidth) + (i / 8)];
            }
            if (byte & 0x80)
            {
                status = GC9A01_WritePixel(x + i, y, color);
            }
        }
    }

    return status;
}

/**
 * @brief Renderiza un carácter ASCII imprimible (32..126) en la pantalla.
 *
 * @details Abre una ventana del tamaño de la celda y vuelca el glifo fila a fila
 *          dentro de una única transacción RAMWR (CS bajo), en lugar de un
 *          GC9A01_WritePixel() por píxel. Cada fila de la fuente es un uint16_t
 *          con el píxel izquierdo en el bit 15, de ahí el límite de 16 px de ancho.
 *
 * @param x Columna superior izquierda de la celda del carácter.
 * @param y Fila superior izquierda de la celda del carácter.
 * @param c Carácter a mostrar (fuera de 32..126 se ignora y devuelve GC9A01_OK).
 * @param font Puntero a la definición de la fuente (lcd_fonts.h).
 * @param foreground Color del carácter en formato RGB565.
 * @param background Color de fondo de la celda en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_Putc(uint16_t x, uint16_t y, char c, LCD_FontDef_t* font, uint16_t foreground, uint16_t background)
{
    GC9A01_Status_t status;
    uint8_t row[16U * 2U];
    uint16_t color, b;
    uint32_t i, j;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((font == NULL) || (font->data == NULL) ||
        (font->FontWidth == 0U) || (font->FontWidth > 16U) || (font->FontHeight == 0U))
    {
        return GC9A01_INVALID_PARAM;
    }

    if (((uint8_t)c < 32U) || ((uint8_t)c > 126U))
    {
        return GC9A01_OK;
    }

    GC9A01_x = x;
    GC9A01_y = y;
    if (((uint32_t)GC9A01_x + font->FontWidth) > GC9A01_Width)
    {
        GC9A01_y += font->FontHeight;
        GC9A01_x  = 0U;
    }

    /* La celda debe caber completa en pantalla tras el salto de línea: no se
     * recorta un glifo a medias. (gc9a01_WriteAddrWindow también la rechazaría,
     * ya que la GRAM es de 240x240 igual que el cristal.) */
    if ((((uint32_t)GC9A01_x + font->FontWidth) > GC9A01_Width) ||
        (((uint32_t)GC9A01_y + font->FontHeight) > GC9A01_Height))
    {
        return GC9A01_INVALID_PARAM;
    }

    status = gc9a01_WriteAddrWindow(GC9A01_x, GC9A01_y, font->FontWidth, font->FontHeight);
    if (status != GC9A01_OK)
    {
        return status; /* WriteAddrWindow ya liberó CS */
    }

    HAL_GPIO_WritePin(GC9A01_DC_GPIO_Port, GC9A01_DC_Pin, GPIO_PIN_SET);
    for (i = 0U; (i < font->FontHeight) && (status == GC9A01_OK); i++)
    {
        b = font->data[((uint32_t)((uint8_t)c - 32U) * font->FontHeight) + i];
        for (j = 0U; j < font->FontWidth; j++)
        {
            color = ((b << j) & 0x8000U) ? foreground : background;
            row[j * 2U]      = (uint8_t)(color >> 8);
            row[j * 2U + 1U] = (uint8_t)(color & 0xFFU);
        }
        status = gc9a01_SPI_Send(row, (uint16_t)(font->FontWidth * 2U));
    }
    gc9a01_Unselect();

    if (status == GC9A01_OK)
    {
        GC9A01_x += font->FontWidth;
    }
    return status;
}

/**
 * @brief Renderiza una cadena terminada en nulo en la pantalla.
 *
 * @details '\n' baja una línea (FontHeight + 1 px) y vuelve a la columna @p x;
 *          "\n\r" vuelve a la columna 0. Un '\r' suelto se ignora. El salto de
 *          línea automático al llegar al borde lo hace GC9A01_Putc().
 *
 * @param x Columna superior izquierda del primer carácter.
 * @param y Fila superior izquierda del primer carácter.
 * @param str Cadena terminada en nulo.
 * @param font Puntero a la definición de la fuente (lcd_fonts.h).
 * @param foreground Color del texto en formato RGB565.
 * @param background Color de fondo de las celdas en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (se detiene en el primer carácter que falle).
 */
GC9A01_Status_t GC9A01_Puts(uint16_t x, uint16_t y, const char* str, LCD_FontDef_t* font, uint16_t foreground, uint16_t background)
{
    GC9A01_Status_t status;

    if (!GC9A01_Initialized)
    {
        return GC9A01_NOT_INITIALIZED;
    }

    if ((str == NULL) || (font == NULL))
    {
        return GC9A01_INVALID_PARAM;
    }

    GC9A01_x = x;
    GC9A01_y = y;

    while (*str != '\0')
    {
        if (*str == '\n')
        {
            GC9A01_y += font->FontHeight + 1U;
            if (*(str + 1) == '\r')
            {
                GC9A01_x = 0U;
                str++;
            }
            else
            {
                GC9A01_x = x;
            }
            str++;
            continue;
        }
        else if (*str == '\r')
        {
            str++;
            continue;
        }

        status = GC9A01_Putc(GC9A01_x, GC9A01_y, *str++, font, foreground, background);
        if (status != GC9A01_OK)
        {
            return status;
        }
    }

    return GC9A01_OK;
}

/**
 * @brief Calcula el bounding-box en píxeles de una cadena para una fuente dada.
 *
 * @param[in]  str    Puntero a la cadena terminada en nulo.
 * @param[in]  font   Puntero a la definición de la fuente.
 * @param[out] width  Ancho total en píxeles.
 * @param[out] height Alto total en píxeles.
 */
void GC9A01_GetStringSize(const char* str, LCD_FontDef_t* font, uint16_t* width, uint16_t* height)
{
    uint16_t w = 0U;
    if (str == NULL || font == NULL || width == NULL || height == NULL) { return; }
    *height = font->FontHeight;
    while (*str++) { w += font->FontWidth; }
    *width = w;
}