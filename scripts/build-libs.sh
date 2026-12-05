#!/usr/bin/env bash
# Compila cada librería de Librerias/ contra los headers reales de la HAL STM32F4
# (solo headers, sin enlazar), con un main.h mínimo como el que genera CubeMX.
# Detecta: includes faltantes (p. ej. stdbool.h en PCA9685 v2.1.0), tipos/firmas
# incorrectos, funciones no declaradas y headers que no compilan por sí solos.
#
# Uso: scripts/build-libs.sh [LIB ...]   (sin argumentos: todas; sale con 1 si alguna falla)
# Variables: CUBE_F4  raíz con Drivers/{STM32F4xx_HAL_Driver,CMSIS} (por defecto el repo local de CubeIDE)
#            CC       compilador (por defecto arm-none-eabi-gcc)
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

CUBE_F4=${CUBE_F4:-$HOME/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3}
CC=${CC:-arm-none-eabi-gcc}
D=$CUBE_F4/Drivers

# MCU(s) por librería: Black Pill (F411) salvo las que usan periféricos del F429-Discovery.
# ILI9341 en ambos para compilar sus dos ramas (con y sin DMA2D).
mcus() {
    case "$1" in
        ILI9341_Disc1) echo STM32F429xx ;;
        ILI9341)       echo STM32F411xE STM32F429xx ;;
        *)             echo STM32F411xE ;;
    esac
}

# main.h mínimo: igual que el de CubeMX, solo trae la HAL (que NO incluye stdbool.h, string.h, ...).
# stm32f4xx_hal_conf.h: plantilla de ST con todos los módulos habilitados, menos los que
# CubeMX nunca habilitaría en el F411 (las librerías los usan en #ifdef).
stub=$(mktemp -d)
trap 'rm -rf "$stub"' EXIT
cp "$D/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_conf_template.h" "$stub/stm32f4xx_hal_conf.h"
cat >> "$stub/stm32f4xx_hal_conf.h" <<'EOF'
#if defined(STM32F411xE)
#undef HAL_DMA2D_MODULE_ENABLED
#undef HAL_SDRAM_MODULE_ENABLED
#endif
EOF
cat > "$stub/main.h" <<'EOF'
#ifndef __MAIN_H
#define __MAIN_H
#include "stm32f4xx_hal.h"
void Error_Handler(void);
#endif
EOF

CFLAGS=(-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -std=gnu11 -DUSE_HAL_DRIVER
        -Wall -Wextra -Werror=implicit-function-declaration -Werror=implicit-int
        -Werror=incompatible-pointer-types -Werror=int-conversion -Werror=return-type
        -I"$stub" -I"$D/STM32F4xx_HAL_Driver/Inc" -I"$D/CMSIS/Device/ST/STM32F4xx/Include" -I"$D/CMSIS/Include")

libs=("$@")
[ ${#libs[@]} -gt 0 ] || for d in Librerias/*/; do libs+=("$(basename "$d")"); done

fail=()
for lib in "${libs[@]}"; do
    dir=Librerias/$lib
    [ -d "$dir" ] || { echo "No existe $dir"; fail+=("$lib"); continue; }
    ok=1
    for mcu in $(mcus "$lib"); do
        flags=("${CFLAGS[@]}" -D"$mcu" -I"$dir")
        echo "::group::$lib ($mcu)"
        for f in "$dir"/*.c; do
            [ -e "$f" ] || continue
            echo "  CC  $f"
            "$CC" "${flags[@]}" -c "$f" -o /dev/null || ok=0
        done
        # Cada .h debe compilar solo (como lo incluiría main.c tras main.h).
        for h in "$dir"/*.h; do
            echo "  H   $h"
            printf '#include "main.h"\n#include "%s"\n' "$(basename "$h")" \
                | "$CC" "${flags[@]}" -fsyntax-only -x c - || ok=0
        done
        echo "::endgroup::"
    done
    [ $ok = 1 ] || fail+=("$lib")
done

if [ ${#fail[@]} -gt 0 ]; then
    echo "FALLARON (${#fail[@]}): ${fail[*]}"
    exit 1
fi
echo "Todas compilan (${#libs[@]})."
