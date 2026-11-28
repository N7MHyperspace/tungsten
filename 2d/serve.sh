#!/usr/bin/env bash
#
# Serves the WebAssembly build over HTTP.
# (WebAssembly cannot be loaded from file:// URLs.)
#
# Usage:
#   ./serve.sh            Serve on port 8000
#   ./serve.sh 9000       Serve on port 9000
#
# Environment:
#   HOST   Address to bind (default: 127.0.0.1; use 0.0.0.0 to allow
#          other devices on your network)

set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WEB_DIR="$PROJECT_DIR/build-wasm"
PORT="${1:-8000}"
HOST="${HOST:-127.0.0.1}"

die() { echo "error: $*" >&2; exit 1; }

[[ "$PORT" =~ ^[0-9]+$ ]] || die "port must be a number, got '$PORT'"

if [[ ! -f "$WEB_DIR/box2d_app.html" ]]; then
    die "$WEB_DIR/box2d_app.html not found. Run ./build.sh first."
fi

if command -v python3 >/dev/null 2>&1; then
    PYTHON=python3
elif command -v python >/dev/null 2>&1; then
    PYTHON=python
else
    die "Python 3 is required to run the web server."
fi

echo "Serving $WEB_DIR"
echo "Open http://localhost:$PORT/box2d_app.html"
echo "Press Ctrl+C to stop."
echo

exec "$PYTHON" -m http.server "$PORT" --bind "$HOST" --directory "$WEB_DIR"
