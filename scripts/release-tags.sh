#!/usr/bin/env bash
# Crea un release de GitHub por cada tag libs/<NOMBRE>/vX.Y.Z, adjuntando el zip
# de su carpeta Librerias/<carpeta> en ese tag. Salta los tags que ya tienen
# release, así que se puede volver a ejecutar sin problema.
# Uso: scripts/release-tags.sh [--dry-run]   (sale con 1 si algún release falla)
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"

dry_run=0
case "${1:-}" in
    "")        ;;
    --dry-run) dry_run=1 ;;
    *)         echo "Uso: $0 [--dry-run]" >&2; exit 2 ;;
esac

# Carpetas posibles para cada nombre de tag, en orden de preferencia
# (inverso de tag_name() en lib-versions.sh; PCA9685 vivía en PWM_Module).
lib_dirs() {
    case "$1" in
        DS3231)  echo "DS3231(RTC_Module)" ;;
        NEO6M)   echo NEO_6M ;;
        SI7021)  echo Si7021 ;;
        PCA9685) printf '%s\n' PCA9685 PWM_Module ;;
        *)       echo "$1" ;;
    esac
}

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

created=() skipped=() failed=()
# Orden cronológico: GitHub marca como "Latest" el último release creado.
while IFS= read -r tag; do
    [[ $tag =~ ^libs/([^/]+)/(v[^/]+)$ ]] || continue
    name=${BASH_REMATCH[1]}
    ver=${BASH_REMATCH[2]}

    if gh release view "$tag" >/dev/null 2>&1; then
        echo "[omitido] $tag: ya tiene release"
        skipped+=("$tag")
        continue
    fi

    dir=""
    while IFS= read -r d; do
        if git cat-file -e "$tag:Librerias/$d" 2>/dev/null; then
            dir="Librerias/$d"
            break
        fi
    done < <(lib_dirs "$name")
    if [ -z "$dir" ]; then
        echo "[FALLO] $tag: no se encuentra la carpeta de $name en el tag" >&2
        failed+=("$tag")
        continue
    fi

    zip="$tmp/$name-$ver.zip"
    if [ "$dry_run" -eq 1 ]; then
        echo "[dry-run] $tag: $dir -> $name-$ver.zip, título \"$name $ver\""
        created+=("$tag")
        continue
    fi

    echo "[crear] $tag"
    if git archive --format=zip --prefix="$name/" -o "$zip" "$tag:$dir" \
        && gh release create "$tag" --verify-tag --notes-from-tag --title "$name $ver" "$zip"; then
        created+=("$tag")
    else
        echo "[FALLO] $tag: error al crear el release" >&2
        failed+=("$tag")
    fi
    rm -f "$zip"
done < <(git tag -l 'libs/*/v*' --sort=creatordate)

echo
if [ "$dry_run" -eq 1 ]; then label="Se crearían"; else label="Creados"; fi
echo "$label: ${#created[@]}  Omitidos: ${#skipped[@]}  Fallidos: ${#failed[@]}"
for t in "${failed[@]}"; do
    echo "  fallo: $t"
done
[ "${#failed[@]}" -eq 0 ]
