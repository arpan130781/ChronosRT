#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
JFX_DIR="${ROOT_DIR}/third_party/javafx"
OUT_MAIN="${ROOT_DIR}/visualization/javafx/build/classes"
SERVER_BIN="${ROOT_DIR}/build/dev/visualization/server/chronos_live_server"
PORT="${CHRONOS_TCP_PORT:-9090}"

if [ ! -f "${OUT_MAIN}/chronos/vis/ChronosDashboardApp.class" ]; then
    bash "${ROOT_DIR}/visualization/javafx/build_javafx.sh"
fi

SERVER_PID=""
cleanup() {
    if [ -n "${SERVER_PID}" ]; then
        kill "${SERVER_PID}" >/dev/null 2>&1 || true
        wait "${SERVER_PID}" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT

if [ -x "${SERVER_BIN}" ]; then
    "${SERVER_BIN}" --port "${PORT}" &
    SERVER_PID=$!
    sleep 0.3
fi

exec /usr/bin/java --module-path "${JFX_DIR}" --add-modules javafx.controls \
    -cp "${OUT_MAIN}" chronos.vis.ChronosDashboardApp --host 127.0.0.1 --port "${PORT}" "$@"
