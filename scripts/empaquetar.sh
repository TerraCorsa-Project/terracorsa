#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
#
# Builds the Linux package: terracorsa-<version>-linux-x64.tar.gz (+ .sha256).
#
# The package always carries the same contents: the two binaries, LICENSE,
# README.md, README.en.md, CONTRIBUTING.md, docs/, a short LEEME.txt, the
# third-party license notice and SHA256SUMS. The list of files comes from
# scripts/paquete-contenido.txt, which scripts/empaquetar.ps1 reads too, so the
# Windows package and the Linux one cannot drift apart.
#
# Usage: scripts/empaquetar.sh [--version X.Y.Z] [--profile release|debug]
#                              [--out DIR] [--no-build] [--check] [--offline]
#
# Exit codes: 0 done, 1 packaging error, 2 bad usage, and whatever cargo says if
# the build fails (99 when a memory-aware wrapper such as cargo-safe.sh asks to
# wait and retry).
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(cd "$here/.." && pwd)
cd "$root"

version=""
profile="release"
out="dist"
no_build=0
check=0
offline=0

say() { printf '%s\n' "$*"; }
warn() { printf '%s\n' "$*" >&2; }
die() { warn "empaquetar: $*"; exit 1; }

usage() {
    cat <<'AYUDA'
Empaqueta TerraCorsa para Linux: terracorsa-<version>-linux-x64.tar.gz (+ .sha256).

Uso: scripts/empaquetar.sh [opciones]

  --version X.Y.Z        version del paquete (por defecto, la de Cargo.toml;
                         si no coincide con Cargo.toml, se para)
  --profile release|debug  perfil de compilacion (por defecto, release)
  --out DIR              carpeta de salida (por defecto, dist/)
  --no-build             no compila; usa lo que ya haya en target/
  --check                descomprime el paquete y arranca el terracorsa de dentro
  --offline              cargo sin red
  -h, --help             esto

En Windows (Git Bash) delega en scripts/empaquetar.ps1, que saca el .zip.
AYUDA
}

while [ $# -gt 0 ]; do
    case "$1" in
        --version) version=${2:-}; shift 2 ;;
        --version=*) version=${1#*=}; shift ;;
        --profile) profile=${2:-}; shift 2 ;;
        --profile=*) profile=${1#*=}; shift ;;
        --out) out=${2:-}; shift 2 ;;
        --out=*) out=${1#*=}; shift ;;
        --no-build) no_build=1; shift ;;
        --check) check=1; shift ;;
        --offline) offline=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) die "opcion desconocida: $1 (mira --help)" ;;
    esac
done

case "$profile" in
    release|debug) ;;
    *) die "--profile solo admite release o debug, no '$profile'" ;;
esac

# Git Bash on Windows: the Windows package is built by the PowerShell twin, with
# the same flags translated to its parameters.
case "$(uname -s)" in
    MINGW*|MSYS*|CYGWIN*)
        if command -v powershell.exe >/dev/null 2>&1; then
            ps_args=()
            [ -n "$version" ] && ps_args+=(-Version "$version")
            ps_args+=(-BuildProfile "$profile")
            [ "$out" != dist ] && ps_args+=(-OutDir "$out")
            [ "$no_build" -eq 1 ] && ps_args+=(-NoBuild)
            [ "$check" -eq 1 ] && ps_args+=(-Check)
            [ "$offline" -eq 1 ] && ps_args+=(-Offline)
            exec powershell.exe -NoProfile -ExecutionPolicy Bypass \
                -File "$(cygpath -w "$here/empaquetar.ps1")" "${ps_args[@]}"
        fi
        die "esto parece Windows: usa scripts/empaquetar.ps1 y saca el .zip" ;;
esac

system=$(uname -s)
case "$system" in
    Linux) os=linux ;;
    Darwin) os=macos ;;
    *) die "sistema no previsto: $system" ;;
esac
case "$(uname -m)" in
    x86_64|amd64) arch=x64 ;;
    aarch64|arm64) arch=arm64 ;;
    *) die "arquitectura no prevista: $(uname -m)" ;;
esac
platform="$os-$arch"

manifest_version() {
    awk '
        /^\[workspace\.package\]/ { inside = 1; next }
        /^\[/ { inside = 0 }
        inside && /^[[:space:]]*version[[:space:]]*=/ {
            line = $0
            sub(/^[^"]*"/, "", line)
            sub(/".*$/, "", line)
            print line
            exit
        }
    ' Cargo.toml
}

from_manifest=$(manifest_version)
[ -n "$from_manifest" ] || die "no encuentro la version en [workspace.package] de Cargo.toml"
if [ -n "$version" ] && [ "$version" != "$from_manifest" ]; then
    die "me pides la version $version y Cargo.toml dice $from_manifest: sube la version en Cargo.toml primero"
fi
[ -n "$version" ] || version=$from_manifest

name="terracorsa-$version-$platform"
archive="$name.tar.gz"
stage="$out/$name"
cargo=${CARGO:-cargo}

if [ "$profile" != release ]; then
    warn "empaquetar: aviso, perfil $profile: no es lo que se publica y se llama igual que el paquete de release; usa --out otro-sitio si no quieres pisarlo"
fi

[ -f "$here/paquete-contenido.txt" ] || die "falta scripts/paquete-contenido.txt"

say "empaquetar: TerraCorsa $version para $platform (perfil $profile)"

# --- 1. Build ---------------------------------------------------------------
# Only `build`: it already downloads what it needs, and a bare `fetch` does not
# take the -j that the shared wrappers put in the middle of the command line.
if [ "$no_build" -eq 0 ]; then
    say "empaquetar: compilando $version en perfil $profile con $cargo"
    build_args=(build --locked --profile "$profile" -p terracorsa-cli -p terracorsa-app)
    [ "$offline" -eq 1 ] && build_args+=(--offline)
    # The panic messages carry the path of every source file: without this, the
    # home folder (and the user name in it) of whoever builds is in the package.
    flags=()
    [ -n "${RUSTFLAGS:-}" ] && read -r -a flags <<<"$RUSTFLAGS"
    flags+=("--remap-path-prefix=$HOME=home")
    [ -n "${RUSTUP_HOME:-}" ] && flags+=("--remap-path-prefix=$RUSTUP_HOME=rustup")
    [ -n "${CARGO_HOME:-}" ] && flags+=("--remap-path-prefix=$CARGO_HOME=cargo")
    flags+=("--remap-path-prefix=$root=terracorsa")
    CARGO_ENCODED_RUSTFLAGS=$(IFS=$'\x1f'; printf '%s' "${flags[*]}") "$cargo" "${build_args[@]}"
else
    say "empaquetar: sin compilar (--no-build)"
fi

bindir="${CARGO_TARGET_DIR:-target}/$profile"
for binary in terracorsa terracorsa-app; do
    [ -x "$bindir/$binary" ] || die "no esta $bindir/$binary; compila antes (sin --no-build)"
    if grep -qaF "$HOME/" "$bindir/$binary"; then
        die "$binary lleva dentro la ruta de tu carpeta personal; compila con este script (sin --no-build)"
    fi
done

# --- 2. Staging ------------------------------------------------------------
say "empaquetar: preparando $stage"
rm -rf "$stage"
mkdir -p "$stage"
while IFS= read -r entry || [ -n "$entry" ]; do
    entry=${entry%$'\r'}
    case "$entry" in ''|'#'*) continue ;; esac
    [ -e "$entry" ] || die "paquete-contenido.txt pide '$entry', que no existe"
    if [ -d "$entry" ]; then
        cp -R --preserve=mode,timestamps "$entry" "$stage/"
    else
        cp --preserve=mode,timestamps "$entry" "$stage/"
    fi
done < "$here/paquete-contenido.txt"

cp "$bindir/terracorsa" "$stage/terracorsa"
cp "$bindir/terracorsa-app" "$stage/terracorsa-app"
# Same mode bits in every package, whatever they were in the worktree.
find "$stage" -type d -exec chmod 0755 {} +
find "$stage" -type f -exec chmod 0644 {} +
chmod 0755 "$stage/terracorsa" "$stage/terracorsa-app"

# --- 3. LEEME.txt ----------------------------------------------------------
cat > "$stage/LEEME.txt" <<EOF
TerraCorsa $version: paquete para $platform
==============================================================

Que hay aqui
  terracorsa              linea de ordenes
  terracorsa-app          aplicacion de escritorio
  docs/                   como funciona, arquitectura y problemas
  LICENSE                 AGPL-3.0-or-later, el texto completo
  LICENCIAS-TERCEROS.txt  licencias de las bibliotecas que van dentro
  SHA256SUMS              sumas SHA-256 de los dos ejecutables

Como arrancar
  Aplicacion:        ./terracorsa-app
  Linea de ordenes:  ./terracorsa --help
  Si al descomprimir se pierden los permisos: chmod +x terracorsa terracorsa-app

Requisitos
  - curl en el PATH: es lo que descarga los datos y las texturas.
  - Linux: GTK 3 y WebKitGTK 4.1 (Debian/Ubuntu: libgtk-3-0 libwebkit2gtk-4.1-0).
  - Assetto Corsa (2014) para conducir las pistas; Custom Shaders Patch, opcional.
  - No hace falta conexion para generar desde una region ya descargada.

Modos de carga (--profile): tranquilo, equilibrado o a-tope. La pista es la
misma; solo cambian la carga del PC y el tiempo.

Tu primer tramo
  ./terracorsa estimate --bbox sur,oeste,norte,este
  ./terracorsa build --name tramo --mode rally --profile equilibrado \\
      --bbox sur,oeste,norte,este --waypoints "lat,lon;lat,lon" \\
      --out ./out/tramo --online
  Copia ./out/tramo a assettocorsa/content/tracks/tramo y aparecera en el juego.

Comprobar lo que has descargado
  Desde la carpeta donde este el .tar.gz:
    sha256sum -c $archive.sha256
  Dentro del paquete:
    sha256sum -c SHA256SUMS

Mas documentacion: README.md, README.en.md y docs/.
Licencia: AGPL-3.0-or-later (LICENSE). Avisos de terceros: LICENCIAS-TERCEROS.txt.
EOF

# --- 4. Third-party licenses ----------------------------------------------
python=$(command -v python3 || command -v python || true)
[ -n "$python" ] || die "hace falta python3 para el aviso de licencias (scripts/licencias.py)"
licencias_args=(--out "$stage/LICENCIAS-TERCEROS.txt" --version "$version")
[ "$offline" -eq 1 ] && licencias_args+=(--offline)
"$python" "$here/licencias.py" "${licencias_args[@]}" \
    || die "las licencias de las dependencias no valen para AGPL-3.0-or-later"

# --- 5. SHA256SUMS inside the package -------------------------------------
(
    cd "$stage"
    sha256sum terracorsa terracorsa-app > SHA256SUMS
)

# --- 6. Archive, reproducible ---------------------------------------------
epoch=${SOURCE_DATE_EPOCH:-}
if [ -z "$epoch" ] && command -v git >/dev/null 2>&1 && git rev-parse --git-dir >/dev/null 2>&1; then
    epoch=$(git log -1 --format=%ct 2>/dev/null || true)
fi
epoch=${epoch:-0}
find "$stage" -exec touch -h -d "@$epoch" {} +
rm -f "$out/$archive" "$out/$archive.sha256"
(
    cd "$out"
    tar --sort=name --mtime="@$epoch" --owner=0 --group=0 --numeric-owner \
        --pax-option=exthdr.name=%d/PaxHeaders/%f,delete=atime,delete=ctime \
        -cf - "$name" | gzip -n -9 > "$archive"
)
(
    cd "$out"
    sha256sum "$archive" > "$archive.sha256"
)

# --- 7. Optional smoke check ----------------------------------------------
if [ "$check" -eq 1 ]; then
    tmp=$(mktemp -d "${TMPDIR:-/tmp}/terracorsa-check.XXXXXX")
    trap 'rm -rf "$tmp"' EXIT
    tar -xzf "$out/$archive" -C "$tmp"
    if ! help=$("$tmp/$name/terracorsa" --help); then
        die "el terracorsa del paquete no arranca"
    fi
    case "$help" in
        *"TerraCorsa CLI"*) ;;
        *) die "el terracorsa del paquete no da su ayuda: $help" ;;
    esac
    say "empaquetar: comprobado que el terracorsa del paquete arranca (--help)"
    if [ "$os" != linux ]; then
        warn "empaquetar: aviso, no compruebo las dependencias compartidas fuera de Linux"
    elif command -v ldd >/dev/null 2>&1; then
        missing=$(ldd "$tmp/$name/terracorsa-app" 2>/dev/null | awk '/not found/ {print $1}' \
            | sort -u | tr '\n' ' ' || true)
        [ -z "$missing" ] || die "a terracorsa-app le faltan bibliotecas: $missing"
        say "empaquetar: comprobado que terracorsa-app encuentra todas sus bibliotecas"
    fi
    rm -rf "$tmp"
    trap - EXIT
fi

size=$(stat -c %s "$out/$archive")
say "empaquetar: hecho $out/$archive ($size bytes, $((size / 1048576)) MiB)"
say "empaquetar: sumas en $out/$archive.sha256"
cat "$out/$archive.sha256"
