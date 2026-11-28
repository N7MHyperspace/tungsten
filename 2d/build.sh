#!/usr/bin/env bash
#
# Compiles the project.
#
# Usage:
#   ./build.sh                  WebAssembly build (default) -> build-wasm/
#   ./build.sh wasm             WebAssembly build           -> build-wasm/
#   ./build.sh wasm --console   WebAssembly build using Emscripten's default
#                               page (logo header + text console), for
#                               debugging. Without it the page is just the
#                               full-window canvas.
#   ./build.sh native           Native SDL2 build           -> build/
#   ./build.sh clean            Remove both build directories
#
# Environment:
#   BUILD_TYPE   CMake build type (default: Release)
#   EMSDK        Path to the Emscripten SDK (default: ~/emsdk), only used
#                when emcc is not already on PATH.

set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="wasm"
CONSOLE="OFF"

for arg in "$@"; do
    case "$arg" in
        --console)            CONSOLE="ON" ;;
        wasm|native|clean)    TARGET="$arg" ;;
        -h|--help)            sed -n '2,20p' "$0"; exit 0 ;;
        *)                    echo "error: unknown argument '$arg' (use: wasm, native, clean, --console)" >&2; exit 1 ;;
    esac
done
BUILD_TYPE="${BUILD_TYPE:-Release}"
JOBS="$(nproc 2>/dev/null || echo 4)"

die() { echo "error: $*" >&2; exit 1; }

require() {
    command -v "$1" >/dev/null 2>&1 || die "'$1' not found. $2"
}

activate_emscripten() {
    if command -v emcc >/dev/null 2>&1; then
        return
    fi

    local emsdk_dir="${EMSDK:-$HOME/emsdk}"

    if [[ -f "$emsdk_dir/emsdk_env.sh" ]]; then
        echo "Activating Emscripten SDK from $emsdk_dir"
        # shellcheck disable=SC1091
        source "$emsdk_dir/emsdk_env.sh" >/dev/null
    fi

    require emcc "Install the Emscripten SDK:
  git clone https://github.com/emscripten-core/emsdk.git ~/emsdk
  cd ~/emsdk && ./emsdk install latest && ./emsdk activate latest
or set EMSDK to its location."
}

build_wasm() {
    activate_emscripten
    require cmake "Install CMake 3.24 or newer."

    local build_dir="$PROJECT_DIR/build-wasm"

    if [[ "$CONSOLE" == "ON" ]]; then
        echo "==> Configuring WebAssembly build ($BUILD_TYPE, Emscripten page with console)"
    else
        echo "==> Configuring WebAssembly build ($BUILD_TYPE, full-window page)"
    fi

    # Always passed explicitly so the choice never sticks from a previous run.
    emcmake cmake -S "$PROJECT_DIR" -B "$build_dir" \
        -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
        -DBOX2D_APP_EMSCRIPTEN_CONSOLE="$CONSOLE"

    echo "==> Compiling"
    cmake --build "$build_dir" --parallel "$JOBS"

    for file in box2d_app.html box2d_app.js box2d_app.wasm; do
        [[ -f "$build_dir/$file" ]] || die "expected output missing: $build_dir/$file"
    done

    echo
    echo "Build complete: $build_dir/box2d_app.html"
    echo "Start the web server with: ./serve.sh"
}

build_native() {
    require cmake "Install CMake 3.24 or newer and the SDL2 development package."

    local build_dir="$PROJECT_DIR/build"

    echo "==> Configuring native build ($BUILD_TYPE)"
    cmake -S "$PROJECT_DIR" -B "$build_dir" \
        -DCMAKE_BUILD_TYPE="$BUILD_TYPE"

    echo "==> Compiling"
    cmake --build "$build_dir" --parallel "$JOBS"

    echo
    echo "Build complete. Run: $build_dir/box2d_app"
}

case "$TARGET" in
    wasm)   build_wasm ;;
    native) build_native ;;
    clean)
        rm -rf "$PROJECT_DIR/build" "$PROJECT_DIR/build-wasm"
        echo "Removed build/ and build-wasm/"
        ;;
esac
