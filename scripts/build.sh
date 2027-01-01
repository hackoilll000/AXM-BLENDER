#!/usr/bin/env bash
# AXM-BLENDER v10.0.0 Portable Build Script
# Pure ISO C11 + AXM-LANG (0.5.1-beta) — Zero OpenMP / libgomp / Node runtime.
set -euo pipefail

mkdir -p build outputs

OS="$(uname -s 2>/dev/null || echo Linux)"
ARCH="$(uname -m 2>/dev/null || echo x86_64)"
CC="${CC:-cc}"

if ! command -v "$CC" >/dev/null 2>&1; then
    if command -v gcc >/dev/null 2>&1; then CC="gcc"
    elif command -v clang >/dev/null 2>&1; then CC="clang"
    else
        echo "[AXM-BLENDER] ERROR: No C11 compiler found (cc/gcc/clang)." >&2
        exit 1
    fi
fi

AXMC_MODE="iso-c11-ffi"
if command -v axmc >/dev/null 2>&1; then
    AXMC_MODE="axmc+c11-ffi"
    echo "[AXM-BLENDER] Detected axmc: $(axmc --version 2>/dev/null || echo present)"
elif [[ "${AXM_FETCH_AXMC:-0}" == "1" ]] && command -v curl >/dev/null 2>&1; then
    echo "[AXM-BLENDER] AXM_FETCH_AXMC=1 set; checking AXM-LANG release..."
    # Optional best-effort fetch; continues cleanly on ISO C11 FFI if unavailable.
    curl -fsSL "https://github.com/hackoilll000/AXM-LANG/releases/latest/download/axmc-${OS}-${ARCH}" -o build/axmc 2>/dev/null && chmod +x build/axmc && AXMC_MODE="axmc+c11-ffi" || true
fi

OUT="build/axm-blender"
CFLAGS="-std=c11 -O3 -Wall -Wextra -Werror -DNDEBUG"
LDFLAGS="-lm -lpthread"

case "$OS" in
    Darwin*)
        STRIP_CMD="strip -x"
        LDFLAGS="-lm -lpthread"
        ;;
    MINGW*|MSYS*|CYGWIN*)
        OUT="build/axm-blender.exe"
        STRIP_CMD="strip --strip-all"
        LDFLAGS="-lm -lpthread -lws2_32"
        ;;
    *Android*|Linux*)
        if [[ -n "${PREFIX:-}" && "$PREFIX" == *com.termux* ]]; then
            echo "[AXM-BLENDER] Detected Termux/Android ($ARCH)"
        fi
        STRIP_CMD="strip --strip-all"
        LDFLAGS="-lm -lpthread -ldl"
        ;;
    *)
        STRIP_CMD="strip --strip-all"
        LDFLAGS="-lm -lpthread -ldl"
        ;;
esac

# Optional hardware WebGPU native linkage when preinstalled
if [[ -f /usr/local/lib/libwgpu_native.so || -f /usr/lib/libwgpu_native.so ]]; then
    echo "[AXM-BLENDER] Optional libwgpu_native detected (loaded dynamically via dlopen)."
fi

SRCS=(
    ffi/axm_pool.c
    ffi/axm_simd.c
    ffi/wgpu_backend.c
    ffi/axm_png.c
    ffi/axm_mesh.c
    ffi/axm_bvh.c
    ffi/sph_simd.c
    ffi/physics_c11.c
    ffi/gltf_loader.c
    ffi/axm_renderer.c
    ffi/axm_qa.c
    ffi/axm_mcp.c
    ffi/axm_preview.c
    ffi/axm_main.c
)

echo "[AXM-BLENDER v10.0.0] Building $OUT ($OS/$ARCH, $CC, mode=$AXMC_MODE)..."
# shellcheck disable=SC2086
"$CC" $CFLAGS "${SRCS[@]}" $LDFLAGS -o "$OUT"

if command -v strip >/dev/null 2>&1; then
    # shellcheck disable=SC2086
    $STRIP_CMD "$OUT" || true
fi

BYTES=$(wc -c < "$OUT" | tr -d ' ')
echo "[AXM-BLENDER v10.0.0] Built $OUT (${BYTES} bytes)"

if [[ "$BYTES" -gt 1572864 ]]; then
    echo "[AXM-BLENDER] WARNING: binary exceeds 1.5 MiB target (${BYTES} bytes)" >&2
fi

if command -v ldd >/dev/null 2>&1 && [[ "$OS" != Darwin* ]]; then
    if ldd "$OUT" 2>/dev/null | grep -qi "libgomp\|libomp"; then
        echo "[AXM-BLENDER] ERROR: OpenMP runtime linked unexpectedly!" >&2
        exit 1
    fi
fi
