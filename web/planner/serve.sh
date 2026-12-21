#!/usr/bin/env bash
# Serve dist/ on this machine: http://localhost:${PORT:-8080}/
# Any static server will do; the page only needs .wasm served as
# application/wasm.
set -euo pipefail
cd "$(dirname "$0")"
PORT=${PORT:-8080}
# Every minute while the server runs, the operations record and the old
# element sets for the departures board (record.sh). The loop ends within a
# minute of the server: the server takes over this shell's process id.
( while kill -0 $$ 2>/dev/null; do ./record.sh || true; sleep 60; done ) &
if command -v php >/dev/null; then
    exec php -S "127.0.0.1:$PORT" -t dist
fi
exec emrun --no_browser --port "$PORT" dist
