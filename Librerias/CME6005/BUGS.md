# CME6005 — Bugs y pendientes

Revisión de `CME6005.c` / `CME6005.h` (v1.0.0) contra el formato de trama WWVB de NIST y el datasheet `CME6005.pdf`.

**Estado:** sin corregir. Sin pruebas en hardware.

Los campos de minutos, horas, día del año, año y corrección UT1 (bits 1–53) se decodifican correctamente. `Init`, `PowerOn` y `PowerDown` respetan la polaridad de PON (LOW = encendido) y el tiempo de setup del datasheet (máx. 2 s).

---

## Bugs

### 1. Bits 54–58 desplazados una posición
**Ubicación:** [CME6005.c:162-165](CME6005.c#L162-L165)

Formato NIST: bit 54 = sin uso, 55 = LYI (año bisiesto), 56 = LSW (segundo intercalar), 57–58 = DST.
El código lee LYI en 54, LSW en 55 y DST en 56–57, así que los tres indicadores salen mal.

```c
/* ---- Indicadores (bits 55-58) ---- */
t->anio_bisiesto      = b[55];
t->segundo_intercalar = b[56];
t->dst = (uint8_t)((b[57] << 1U) | b[58]);
```

También corregir la tabla del comentario de `decodificar_trama()`:
- [CME6005.c:121](CME6005.c#L121): signo UT1 es `+,-,+` (bit 38 también es `+`).
- [CME6005.c:128-133](CME6005.c#L128-L133): 54 sin uso, 55 LYI, 56 LSW, 57–58 DST.

### 2. Solo se decodifica, como mucho, una trama de cada dos
**Ubicación:** [CME6005.c:321-325](CME6005.c#L321-L325), [CME6005.c:361-363](CME6005.c#L361-L363)

Al completar la trama (segundo 59) el estado pasa a `FRAME_READY`, y el pulso del segundo 0 se ignora (`default`).
`GetTime()` regresa a `SYNCING`, que exige ver de nuevo los marcadores 59 + 0, y esos ya pasaron, así que la trama siguiente se pierde.
El comentario "sin volver a buscar sincronía" contradice lo que hace el código.

**Solución propuesta:** seguir en `RECEIVING` y usar una bandera aparte para "trama lista".

```c
if (CME6005_bit_actual >= WWVB_FRAME_BITS)
{
    decodificar_trama();
    CME6005_trama_lista = 1U;   /* IsFrameReady la lee, GetTime la limpia */
    CME6005_bit_actual = 0U;    /* el siguiente pulso es el marcador del segundo 0 */
}
```

### 3. Un marcador en posición de datos se acepta con valor 2
**Ubicación:** [CME6005.c:308-317](CME6005.c#L308-L317)

Solo se valida que las posiciones de marcador reciban un marcador, y no al revés.
Si llega un pulso de 800 ms en una posición de datos se guarda `BIT_MARCADOR = 2`, que entra en las sumas BCD y corrompe el valor sin que nada lo detecte.

```c
if (es_posicion_marcador(CME6005_bit_actual) != (tipo_bit == BIT_MARCADOR))
{
    CME6005_Reset();
    break;
}
```

### 4. `clasificar_pulso()` no tiene límites inferior ni superior
**Ubicación:** [CME6005.c:63-77](CME6005.c#L63-L77)

- Un pico de ruido de pocos ms se clasifica como bit "0" y desplaza toda la trama. Solo se detecta, con suerte, en el siguiente marcador.
- Un `CME6005_inicio_pulso` viejo (por ejemplo, si tras `PowerOn` el primer flanco es de bajada) da una duración enorme que se toma como marcador y puede provocar una sincronización falsa.

**Solución propuesta:** agregar `BIT_INVALIDO` para pulsos de menos de ~100 ms o más de ~1000 ms. En `RECEIVING` → `CME6005_Reset()`; en `SYNCING` → reiniciar `marcadores_consecutivos`.
Definir ambos límites como `#define` en el header para poder calibrarlos en campo.

### 5. No se validan rangos de los valores decodificados
**Ubicación:** [CME6005.c:135-166](CME6005.c#L135-L166)

Con ruido de RF, una trama puede tener todos los marcadores correctos y algún bit volteado.
Validar minutos ≤ 59, horas ≤ 23, día del año entre 1 y 366, y cada dígito BCD ≤ 9. Si algo falla, descartar la trama.
`CME6005_FRAME_ERROR` ya está definido en el header y nunca se usa.

### 6. Faltan `volatile` y protección en el acceso ISR ↔ main
**Ubicación:** [CME6005.c:45-50](CME6005.c#L45-L50), [CME6005.c:356-359](CME6005.c#L356-L359)

- `CME6005_estado` (o la bandera nueva del punto 2) se escribe desde la ISR y se lee en un bucle desde main. Sin `volatile`, con LTO o inlining, `while (!CME6005_IsFrameReady());` puede quedarse colgado.
- Con el cambio del punto 2, la ISR podría sobrescribir `CME6005_tiempo` durante el `memcpy` de `GetTime()`. Hacer la copia con las interrupciones deshabilitadas (`__disable_irq()` / `__enable_irq()`).

---

## Por verificar en hardware

### 7. Polaridad de NTCO
El datasheet solo indica que TCO es la salida "positiva" y TCON la "negativa". No especifica qué nivel corresponde a la portadora reducida, así que la afirmación del header ("NTCO HIGH = portadora caída") no está confirmada.

**Prueba:** imprimir las duraciones medidas con buena señal. Si la mayoría salen alrededor de ~800 ms, la polaridad está invertida: los "0" se leen como marcadores y nunca se sincroniza.

---

## Menores

- **`NTCO_GPIO_Port` / `NTCO_GPIO_Pin` sin uso** ([CME6005.c:42-43](CME6005.c#L42-L43)). Opción: quitarlos, o usarlos para un único `CME6005_NTCO_EXTI_Callback()` que lea el pin y decida si el flanco fue de subida o de bajada.
- **`PowerOn()` no limpia `CME6005_inicio_pulso`** ([CME6005.c:207-209](CME6005.c#L207-L209)). Queda cubierto si se aplica el punto 4.
- **`GetTime(NULL)` devuelve `CME6005_OK` y además consume la trama** ([CME6005.c:356-365](CME6005.c#L356-L365)). Debería devolver `CME6005_ERROR`.
- **Comentario del bit 0** ([CME6005.c:104](CME6005.c#L104)): según NIST, el bit 0 es el marcador de referencia de trama y el 59 es P0. Solo afecta a la documentación.
- **Indentación** ([CME6005.c:190](CME6005.c#L190)): espacios en lugar de tabuladores.

---

## Checklist

- [x] 1. Bits 54–58 + comentarios de la tabla (y tabla DST: 11=vigente, 10=comienza)
- [x] 2. Recepción continua con bandera `trama_lista`
- [x] 3. Rechazar marcador en posición de datos
- [x] 4. `BIT_INVALIDO` con límites configurables
- [x] 5. Validación de rangos → `CME6005_FRAME_ERROR`
- [x] 6. `volatile` + copia atómica en `GetTime()`
- [ ] 7. Verificar polaridad de NTCO en hardware
- [ ] Menores
- [ ] Prueba en PC que simule una trama conocida y verifique la decodificación
