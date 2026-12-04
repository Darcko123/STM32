#!/usr/bin/env bash
# Estado de versiones por librería: Librerias/<carpeta>/VERSION frente al último
# tag libs/<TAG>/vX.Y.Z alcanzable desde HEAD y la fila de la tabla del README raíz.
# Uso: scripts/lib-versions.sh   (sale con 1 si hay alguna incoherencia)
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

# Nombre usado en los tags cuando difiere de la carpeta (histórico: no renombrar).
tag_name() {
    case "$1" in
        "DS3231(RTC_Module)") echo DS3231 ;;
        NEO_6M)               echo NEO6M ;;
        Si7021)               echo SI7021 ;;
        *)                    echo "$1" ;;
    esac
}

fail=0
printf '%-20s %-26s %-9s %-9s %s\n' CARPETA PREFIJO_TAG VERSION ULT_TAG ESTADO
for dir in Librerias/*/; do
    lib=$(basename "$dir")
    tag=$(tag_name "$lib")
    ver=$(tr -d '[:space:]' 2>/dev/null < "$dir/VERSION" || true)
    last=$(git tag -l "libs/$tag/v*" --merged HEAD --sort=-v:refname | head -1)
    last=${last##*/v}

    if [ -z "$ver" ]; then
        state="sin VERSION (no publicada)"
    elif [ "$ver" = "$last" ]; then
        state=OK
    elif [ -z "$last" ] || [ "$(printf '%s\n%s\n' "$last" "$ver" | sort -V | tail -1)" = "$ver" ]; then
        state="PENDIENTE: crear tag libs/$tag/v$ver"
    else
        state="ERROR: VERSION menor que el último tag"; fail=1
    fi

    # La fila del README raíz escapa los paréntesis del enlace: DS3231\(RTC_Module\)
    if [ -n "$ver" ] && ! grep -qF "Librerias/$(sed 's/[()]/\\&/g' <<< "$lib")/) | v$ver |" README.md; then
        state="$state; README raíz no muestra v$ver"; fail=1
    fi

    printf '%-20s %-26s %-9s %-9s %s\n' "$lib" "libs/$tag/" "${ver:--}" "${last:--}" "$state"
done
exit $fail
