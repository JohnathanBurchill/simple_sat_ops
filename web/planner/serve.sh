#!/usr/bin/env bash
# Serve dist/ on this machine: http://localhost:${PORT:-8080}/
# Any static server will do; the page only needs .wasm served as
# application/wasm.
set -euo pipefail
cd "$(dirname "$0")"
PORT=${PORT:-8080}
if command -v php >/dev/null; then
    exec php -S "127.0.0.1:$PORT" -t dist
fi
exec emrun --no_browser --port "$PORT" dist
