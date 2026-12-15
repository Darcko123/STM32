/**
 * @file GC9A01.h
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

#ifndef GC9A01_H
#define GC9A01_H

// ============================================================================
// INCLUDES
// ============================================================================

#include "main.h"
#include "lcd_fonts.h"
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <float.h>

// ============================================================================
// MACROS Y CONSTANTES GC9A01
// ============================================================================

/* -- Dimensiones visibles del panel -- */
#define GC9A01_WIDTH        240U  /**< Ancho visible del panel en píxeles (columnas) */
#define GC9A01_HEIGHT       240U  /**< Alto visible del panel en píxeles (filas)     */

/* -- Tipo de panel --
 *
 * Los módulos redondos de 1.28" con GC9A01 son IPS: su polaridad de inversión va al
 * revés que la de un TN y, sin INVON, todos los colores salen en negativo. Es el
 * equivalente al parámetro "ips = true" de los ejemplos de Arduino_GFX. Ponerlo a 0
 * si el negro se ve blanco. */
#ifndef GC9A01_IPS
#define GC9A01_IPS          1
#endif

/* -- Retardos (ms), los mismos de Arduino_GC9A01.h -- */
#define GC9A01_RST_DELAY    200U  /**< Espera en cada flanco del reset por hardware */
#define GC9A01_SLPIN_DELAY  120U  /**< Espera tras entrar en modo Sleep             */
#define GC9A01_SLPOUT_DELAY 120U  /**< Espera tras salir del modo Sleep             */
#define GC9A01_DISPON_DELAY 20U   /**< Espera tras habilitar la salida              */

/* -- Comandos GC9A01 -- */
#define GC9A01_CMD_SLPIN     0x10U  /**< Entra en modo Sleep                           */
#define GC9A01_CMD_SLPOUT    0x11U  /**< Sale del modo Sleep                           */
#define GC9A01_CMD_INVOFF    0x20U  /**< Desactiva la inversión de color               */
#define GC9A01_CMD_INVON     0x21U  /**< Activa la inversión de color                  */
#define GC9A01_CMD_DISPOFF   0x28U  /**< Apaga la pantalla                             */
#define GC9A01_CMD_DISPON    0x29U  /**< Enciende la pantalla                          */
#define GC9A01_CMD_CASET     0x2AU  /**< Establece la ventana de columna (eje X)       */
#define GC9A01_CMD_RASET     0x2BU  /**< Establece la ventana de fila (eje Y)          */
#define GC9A01_CMD_RAMWR     0x2CU  /**< Escritura en RAM (inicio de transferencia)    */
#define GC9A01_CMD_MADCTL    0x36U  /**< Control de acceso a memoria (rotación/espejo) */

/* -- Bits del registro MADCTL -- */
#define GC9A01_MADCTL_MY     0x80U  /**< Espejo vertical (Mirror Y)    */
#define GC9A01_MADCTL_MX     0x40U  /**< Espejo horizontal (Mirror X)  */
#define GC9A01_MADCTL_MV     0x20U  /**< Intercambio de ejes (Swap XY) */
#define GC9A01_MADCTL_BGR    0x08U  /**< Orden de color BGR            */

// ============================================================================
// COLORES
// ============================================================================
/* -- Colores predefinidos (RGB565) -- */
#define RGB565(r, g, b) ((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3))
#define RGB16TO24(c) ((((uint32_t)(c) & 0xF800) << 8) | (((c) & 0x07E0) << 5) | (((c) & 0x1F) << 3))

#define GC9A01_COLOR_ALICEBLUE         RGB565(240, 248, 248)
#define GC9A01_COLOR_ANTIQUEWHITE      RGB565(248, 236, 216)
#define GC9A01_COLOR_AQUA              RGB565(0, 252, 248)
#define GC9A01_COLOR_AQUAMARINE        RGB565(128, 252, 216)
#define GC9A01_COLOR_AZURE             RGB565(240, 252, 248)
#define GC9A01_COLOR_BEIGE             RGB565(248, 244, 224)
#define GC9A01_COLOR_BISQUE            RGB565(248, 228, 200)
#define GC9A01_COLOR_BLACK             RGB565(0, 0, 0)
#define GC9A01_COLOR_BLANCHEDALMOND    RGB565(248, 236, 208)
#define GC9A01_COLOR_BLUE              RGB565(0, 0, 248)
#define GC9A01_COLOR_BLUEVIOLET        RGB565(136, 44, 224)
#define GC9A01_COLOR_BROWN             RGB565(168, 44, 40)
#define GC9A01_COLOR_BURLYWOOD         RGB565(224, 184, 136)
#define GC9A01_COLOR_CADETBLUE         RGB565(96, 160, 160)
#define GC9A01_COLOR_CHARTREUSE        RGB565(128, 252, 0)
#define GC9A01_COLOR_CHOCOLATE         RGB565(208, 104, 32)
#define GC9A01_COLOR_CORAL             RGB565(248, 128, 80)
#define GC9A01_COLOR_CORNFLOWERBLUE    RGB565(104, 148, 240)
#define GC9A01_COLOR_CORNSILK          RGB565(248, 248, 224)
#define GC9A01_COLOR_CRIMSON           RGB565(224, 20, 64)
#define GC9A01_COLOR_CYAN              RGB565(0, 252, 248)
#define GC9A01_COLOR_DARKBLUE          RGB565(0, 0, 136)
#define GC9A01_COLOR_DARKCYAN          RGB565(0, 140, 136)
#define GC9A01_COLOR_DARKGOLDENROD     RGB565(184, 136, 8)
#define GC9A01_COLOR_DARKGRAY          RGB565(168, 168, 168)
#define GC9A01_COLOR_DARKGREEN         RGB565(0, 100, 0)
#define GC9A01_COLOR_DARKGREY          RGB565(168, 168, 168)
#define GC9A01_COLOR_DARKKHAKI         RGB565(192, 184, 104)
#define GC9A01_COLOR_DARKMAGENTA       RGB565(136, 0, 136)
#define GC9A01_COLOR_DARKOLIVEGREEN    RGB565(88, 108, 48)
#define GC9A01_COLOR_DARKORANGE        RGB565(248, 140, 0)
#define GC9A01_COLOR_DARKORCHID        RGB565(152, 52, 208)
#define GC9A01_COLOR_DARKRED           RGB565(136, 0, 0)
#define GC9A01_COLOR_DARKSALMON        RGB565(232, 152, 120)
#define GC9A01_COLOR_DARKSEAGREEN      RGB565(144, 188, 144)
#define GC9A01_COLOR_DARKSLATEBLUE     RGB565(72, 60, 136)
#define GC9A01_COLOR_DARKSLATEGRAY     RGB565(48, 80, 80)
#define GC9A01_COLOR_DARKSLATEGREY     RGB565(48, 80, 80)
#define GC9A01_COLOR_DARKTURQUOISE     RGB565(0, 208, 208)
#define GC9A01_COLOR_DARKVIOLET        RGB565(152, 0, 208)
#define GC9A01_COLOR_DEEPPINK          RGB565(248, 20, 144)
#define GC9A01_COLOR_DEEPSKYBLUE       RGB565(0, 192, 248)
#define GC9A01_COLOR_DIMGRAY           RGB565(104, 104, 104)
#define GC9A01_COLOR_DIMGREY           RGB565(104, 104, 104)
#define GC9A01_COLOR_DODGERBLUE        RGB565(32, 144, 248)
#define GC9A01_COLOR_FIREBRICK         RGB565(176, 36, 32)
#define GC9A01_COLOR_FLORALWHITE       RGB565(248, 252, 240)
#define GC9A01_COLOR_FORESTGREEN       RGB565(32, 140, 32)
#define GC9A01_COLOR_FUCHSIA           RGB565(248, 0, 248)
#define GC9A01_COLOR_GAINSBORO         RGB565(224, 220, 224)
#define GC9A01_COLOR_GHOSTWHITE        RGB565(248, 248, 248)
#define GC9A01_COLOR_GOLD              RGB565(248, 216, 0)
#define GC9A01_COLOR_GOLDENROD         RGB565(216, 164, 32)
#define GC9A01_COLOR_GRAY              RGB565(128, 128, 128)
#define GC9A01_COLOR_GREEN             RGB565(0, 128, 0)
#define GC9A01_COLOR_GREENYELLOW       RGB565(176, 252, 48)
#define GC9A01_COLOR_GREY              RGB565(128, 128, 128)
#define GC9A01_COLOR_HONEYDEW          RGB565(240, 252, 240)
#define GC9A01_COLOR_HOTPINK           RGB565(248, 104, 184)
#define GC9A01_COLOR_INDIANRED         RGB565(208, 92, 96)
#define GC9A01_COLOR_INDIGO            RGB565(72, 0, 128)
#define GC9A01_COLOR_IVORY             RGB565(248, 252, 240)
#define GC9A01_COLOR_KHAKI             RGB565(240, 232, 144)
#define GC9A01_COLOR_LAVENDER          RGB565(232, 232, 248)
#define GC9A01_COLOR_LAVENDERBLUSH     RGB565(248, 240, 248)
#define GC9A01_COLOR_LAWNGREEN         RGB565(128, 252, 0)
#define GC9A01_COLOR_LEMONCHIFFON      RGB565(248, 252, 208)
#define GC9A01_COLOR_LIGHTBLUE         RGB565(176, 216, 232)
#define GC9A01_COLOR_LIGHTCORAL        RGB565(240, 128, 128)
#define GC9A01_COLOR_LIGHTCYAN         RGB565(224, 252, 248)
#define GC9A01_COLOR_LIGHTGOLDENRODYELLOW RGB565(248, 252, 208)
#define GC9A01_COLOR_LIGHTGRAY         RGB565(208, 212, 208)
#define GC9A01_COLOR_LIGHTGREEN        RGB565(144, 240, 144)
#define GC9A01_COLOR_LIGHTGREY         RGB565(208, 212, 208)
#define GC9A01_COLOR_LIGHTPINK         RGB565(248, 184, 192)
#define GC9A01_COLOR_LIGHTSALMON       RGB565(248, 160, 120)
#define GC9A01_COLOR_LIGHTSEAGREEN     RGB565(32, 180, 168)
#define GC9A01_COLOR_LIGHTSKYBLUE      RGB565(136, 208, 248)
#define GC9A01_COLOR_LIGHTSLATEGRAY    RGB565(120, 136, 152)
#define GC9A01_COLOR_LIGHTSLATEGREY    RGB565(120, 136, 152)
#define GC9A01_COLOR_LIGHTSTEELBLUE    RGB565(176, 196, 224)
#define GC9A01_COLOR_LIGHTYELLOW       RGB565(248, 252, 224)
#define GC9A01_COLOR_LIME              RGB565(0, 252, 0)
#define GC9A01_COLOR_LIMEGREEN         RGB565(48, 204, 48)
#define GC9A01_COLOR_LINEN             RGB565(248, 240, 232)
#define GC9A01_COLOR_MAGENTA           RGB565(248, 0, 248)
#define GC9A01_COLOR_MAROON            RGB565(128, 0, 0)
#define GC9A01_COLOR_MEDIUMAQUAMARINE  RGB565(104, 204, 168)
#define GC9A01_COLOR_MEDIUMBLUE        RGB565(0, 0, 208)
#define GC9A01_COLOR_MEDIUMORCHID      RGB565(184, 84, 208)
#define GC9A01_COLOR_MEDIUMPURPLE      RGB565(144, 112, 216)
#define GC9A01_COLOR_MEDIUMSEAGREEN    RGB565(64, 180, 112)
#define GC9A01_COLOR_MEDIUMSLATEBLUE   RGB565(120, 104, 240)
#define GC9A01_COLOR_MEDIUMSPRINGGREEN RGB565(0, 252, 152)
#define GC9A01_COLOR_MEDIUMTURQUOISE   RGB565(72, 208, 208)
#define GC9A01_COLOR_MEDIUMVIOLETRED   RGB565(200, 20, 136)
#define GC9A01_COLOR_MIDNIGHTBLUE      RGB565(24, 24, 112)
#define GC9A01_COLOR_MINTCREAM         RGB565(248, 252, 248)
#define GC9A01_COLOR_MISTYROSE         RGB565(248, 228, 224)
#define GC9A01_COLOR_MOCCASIN          RGB565(248, 228, 184)
#define GC9A01_COLOR_NAVAJOWHITE       RGB565(248, 224, 176)
#define GC9A01_COLOR_NAVY              RGB565(0, 0, 128)
#define GC9A01_COLOR_OLDLACE           RGB565(248, 244, 232)
#define GC9A01_COLOR_OLIVE             RGB565(128, 128, 0)
#define GC9A01_COLOR_OLIVEDRAB         RGB565(104, 144, 32)
#define GC9A01_COLOR_ORANGE            RGB565(248, 164, 0)
#define GC9A01_COLOR_ORANGERED         RGB565(248, 68, 0)
#define GC9A01_COLOR_ORCHID            RGB565(216, 112, 216)
#define GC9A01_COLOR_PALEGOLDENROD     RGB565(240, 232, 168)
#define GC9A01_COLOR_PALEGREEN         RGB565(152, 252, 152)
#define GC9A01_COLOR_PALETURQUOISE     RGB565(176, 240, 240)
#define GC9A01_COLOR_PALEVIOLETRED     RGB565(216, 112, 144)
#define GC9A01_COLOR_PAPAYAWHIP        RGB565(248, 240, 216)
#define GC9A01_COLOR_PEACHPUFF         RGB565(248, 220, 184)
#define GC9A01_COLOR_PERU              RGB565(208, 132, 64)
#define GC9A01_COLOR_PINK              RGB565(248, 192, 200)
#define GC9A01_COLOR_PLUM              RGB565(224, 160, 224)
#define GC9A01_COLOR_POWDERBLUE        RGB565(176, 224, 232)
#define GC9A01_COLOR_PURPLE            RGB565(128, 0, 128)
#define GC9A01_COLOR_RED               RGB565(248, 0, 0)
#define GC9A01_COLOR_ROSYBROWN         RGB565(192, 144, 144)
#define GC9A01_COLOR_ROYALBLUE         RGB565(64, 104, 224)
#define GC9A01_COLOR_SADDLEBROWN       RGB565(136, 68, 16)
#define GC9A01_COLOR_SALMON            RGB565(248, 128, 112)
#define GC9A01_COLOR_SANDYBROWN        RGB565(248, 164, 96)
#define GC9A01_COLOR_SEAGREEN          RGB565(48, 140, 88)
#define GC9A01_COLOR_SEASHELL          RGB565(248, 244, 240)
#define GC9A01_COLOR_SIENNA            RGB565(160, 84, 48)
#define GC9A01_COLOR_SILVER            RGB565(192, 192, 192)
#define GC9A01_COLOR_SKYBLUE           RGB565(136, 208, 232)
#define GC9A01_COLOR_SLATEBLUE         RGB565(104, 92, 208)
#define GC9A01_COLOR_SLATEGRAY         RGB565(112, 128, 144)
#define GC9A01_COLOR_SLATEGREY         RGB565(112, 128, 144)
#define GC9A01_COLOR_SNOW              RGB565(248, 252, 248)
#define GC9A01_COLOR_SPRINGGREEN       RGB565(0, 252, 128)
#define GC9A01_COLOR_STEELBLUE         RGB565(72, 132, 184)
#define GC9A01_COLOR_TAN               RGB565(208, 180, 144)
#define GC9A01_COLOR_TEAL              RGB565(0, 128, 128)
#define GC9A01_COLOR_THISTLE           RGB565(216, 192, 216)
#define GC9A01_COLOR_TOMATO            RGB565(248, 100, 72)
#define GC9A01_COLOR_TURQUOISE         RGB565(64, 224, 208)
#define GC9A01_COLOR_VIOLET            RGB565(240, 132, 240)
#define GC9A01_COLOR_WHEAT             RGB565(248, 224, 176)
#define GC9A01_COLOR_WHITE             RGB565(248, 252, 248)
#define GC9A01_COLOR_WHITESMOKE        RGB565(248, 244, 248)
#define GC9A01_COLOR_YELLOW            RGB565(248, 252, 0)
#define GC9A01_COLOR_YELLOWGREEN       RGB565(152, 204, 48)

// ============================================================================
// ENUMERACIONES Y ESTRUCTURAS
// ============================================================================

/**
 * @brief Enumeración para estados de retorno del GC9A01.
 */
typedef enum {
    GC9A01_OK               = 0,    /**< Operación exitosa */
    GC9A01_ERROR            = 1,    /**< Error en la operación */
    GC9A01_TIMEOUT          = 2,    /**< Timeout en la operación */
    GC9A01_NOT_INITIALIZED  = 3,    /**< Módulo no inicializado */
    GC9A01_INVALID_PARAM    = 4     /**< Parámetro inválido */
} GC9A01_Status_t;

/**
 * @brief Opciones de orientación de pantalla para GC9A01_Rotate().
 */
typedef enum {
    GC9A01_Orientation_Portrait_1,    /**< Sin rotación          */
    GC9A01_Orientation_Portrait_2,    /**< Rotación 180°         */
    GC9A01_Orientation_Landscape_1,   /**< Rotación 90°          */
    GC9A01_Orientation_Landscape_2    /**< Rotación 270° (-90°)  */
} GC9A01_Orientation_t;

// ============================================================================
// PROTOTIPOS DE FUNCIONES PÚBLICAS
// ============================================================================

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Ancho lógico activo, ya intercambiado según la rotación en curso.
 *
 * @details Usar esto y no GC9A01_WIDTH en el código de aplicación: GC9A01_WIDTH es la
 *          geometría en Portrait y queda invertida tras un GC9A01_Rotate() a Landscape.
 *
 * @return Ancho en píxeles.
 */
uint16_t GC9A01_GetWidth(void);

/**
 * @brief Alto lógico activo, ya intercambiado según la rotación en curso.
 *
 * @return Alto en píxeles.
 */
uint16_t GC9A01_GetHeight(void);

/**
 * @brief Indica si un píxel cae dentro del área visible del panel redondo.
 *
 * @details El panel es circular: solo se ven los píxeles con
 *          (x - 119.5)² + (y - 119.5)² ≤ 120². Las esquinas del framebuffer 240x240
 *          existen en la GRAM pero no se muestran. Útil para decidir dónde colocar
 *          texto o figuras; las primitivas de dibujo siguen recortando por rectángulo.
 *
 * @param x Columna del píxel.
 * @param y Fila del píxel.
 *
 * @return true si el píxel es visible, false si cae en una esquina oculta o fuera del panel.
 */
bool GC9A01_IsVisible(int16_t x, int16_t y);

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
                             GPIO_TypeDef* RST_GPIOx, uint16_t RST_Pin);

/**
 * @brief Desinicializa el módulo GC9A01, apagando la pantalla y liberando la configuración almacenada.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DeInit(void);

/**
 * @brief Rota la pantalla y actualiza el ancho/alto internos.
 * 
 * @note La geometría interna solo se actualiza si el comando SPI es exitoso.
 *
 * @param[in] orientation Orientación deseada (GC9A01_Orientation_t, en pasos de 90°).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_Rotate(GC9A01_Orientation_t orientation);

/**
 * @brief Activa o desactiva la inversión de color de la pantalla.
 *
 * @param invert true para invertir los colores, false para restaurarlos.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_InvertDisplay(bool invert);

/**
 * @brief Enciende la pantalla: sale del modo Sleep (SLPOUT) y habilita la salida (DISPON).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DisplayOn(void);

/**
 * @brief Apaga la pantalla: deshabilita la salida (DISPOFF) y entra en modo Sleep (SLPIN).
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_DisplayOff(void);

/**
 * @brief Escribe un píxel de color, recortando contra los límites de la pantalla.
 *
 * @param x Columna del píxel.
 * @param y Fila del píxel.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si el píxel cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_WritePixel(int16_t x, int16_t y, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawPixel(int16_t x, int16_t y, uint16_t color);

/**
 * @brief Rellena toda la pantalla con un color (alias de GC9A01_WriteFilledRectangle
 *        sobre el área completa, equivalente a Arduino_GFX::fillScreen()).
 *
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación.
 */
GC9A01_Status_t GC9A01_FillScreen(uint16_t color);

/**
 * @brief Dibuja una línea entre dos puntos (ambos extremos incluidos), recortando
 *        contra los límites de la pantalla.
 *
 * @param x0 Columna del punto inicial.
 * @param y0 Fila del punto inicial.
 * @param x1 Columna del punto final.
 * @param y1 Fila del punto final.
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_OK también si la línea cae fuera de pantalla).
 */
GC9A01_Status_t GC9A01_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);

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
GC9A01_Status_t GC9A01_WriteFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFilledRectangle(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFilledRoundRect(int16_t x0, int16_t y0, int16_t w, int16_t h, int16_t radius, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFilledTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFilledEllipse(int16_t x0, int16_t y0, int16_t rx, int16_t ry, uint16_t color);

/**
 * @brief Dibuja el contorno de un círculo (equivalente a Arduino_GFX::drawCircle()).
 *
 * @details Caso particular de GC9A01_DrawEllipse() con rx == ry == @p r: hereda su
 *          recorte, su validación y su aritmética en 64 bits. Con r == 0 dibuja un píxel.
 *
 * @param x0 Columna del centro.
 * @param y0 Fila del centro.
 * @param r Radio en píxeles (no negativo).
 * @param color Color en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_INVALID_PARAM si r < 0).
 */
GC9A01_Status_t GC9A01_DrawCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);

/**
 * @brief Dibuja un círculo relleno (equivalente a Arduino_GFX::fillCircle()).
 *
 * @details Caso particular de GC9A01_DrawFilledEllipse() con rx == ry == @p r: una
 *          transacción SPI por fila (2 × r + 1 en total).
 *
 * @param x0 Columna del centro.
 * @param y0 Fila del centro.
 * @param r Radio en píxeles (no negativo).
 * @param color Color de relleno en formato RGB565.
 *
 * @return GC9A01_Status_t Estado de la operación (GC9A01_INVALID_PARAM si r < 0).
 */
GC9A01_Status_t GC9A01_DrawFilledCircle(int16_t x0, int16_t y0, int16_t r, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawFilledArc(int16_t x0, int16_t y0, int16_t r1, int16_t r2, float start, float end, uint16_t color);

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
GC9A01_Status_t GC9A01_DrawBitmap(int16_t x, int16_t y, const uint8_t bitmap[], int16_t w, int16_t h, uint16_t color);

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
GC9A01_Status_t GC9A01_Putc(uint16_t x, uint16_t y, char c, LCD_FontDef_t* font, uint16_t foreground, uint16_t background);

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
GC9A01_Status_t GC9A01_Puts(uint16_t x, uint16_t y, const char* str, LCD_FontDef_t* font, uint16_t foreground, uint16_t background);

/**
 * @brief Calcula el bounding-box en píxeles de una cadena para una fuente dada.
 *
 * @param[in]  str    Puntero a la cadena terminada en nulo.
 * @param[in]  font   Puntero a la definición de la fuente.
 * @param[out] width  Ancho total en píxeles.
 * @param[out] height Alto total en píxeles.
 */
void GC9A01_GetStringSize(const char* str, LCD_FontDef_t* font, uint16_t* width, uint16_t* height);

#ifdef __cplusplus
}
#endif

#endif /* GC9A01_H */
