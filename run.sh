#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "[1/3] Building C++17 High Efficiency Hybrid Electric Controller firmware..."
make -C firmware all

echo "[2/3] Running C++17 firmware unit test suites..."
make -C firmware test

echo "[3/3] Starting HTTP + WebSocket Telemetry Bridge on http://127.0.0.1:${PORT:-8080}"
exec node bridge/server.js
