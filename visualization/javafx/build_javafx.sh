#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
JFX_DIR="${ROOT_DIR}/third_party/javafx"
SRC_DIR="${ROOT_DIR}/visualization/javafx/src"
TEST_DIR="${ROOT_DIR}/visualization/javafx/test"
OUT_MAIN="${ROOT_DIR}/visualization/javafx/build/classes"
OUT_TEST="${ROOT_DIR}/visualization/javafx/build/test-classes"

bash "${ROOT_DIR}/scripts/fetch_javafx.sh"

mkdir -p "${OUT_MAIN}" "${OUT_TEST}"

# Compile headless TCP client + parser library first (zero JavaFX requirement)
javac -Xlint:all -Werror -d "${OUT_MAIN}" \
    "${SRC_DIR}/chronos/vis/JsonMini.java" \
    "${SRC_DIR}/chronos/vis/TelemetryFrame.java" \
    "${SRC_DIR}/chronos/vis/SimulationClient.java"

# Compile full JavaFX Dashboard with OpenJFX 17 modules
javac -Xlint:all -Werror --module-path "${JFX_DIR}" --add-modules javafx.controls \
    -cp "${OUT_MAIN}" -d "${OUT_MAIN}" \
    "${SRC_DIR}/chronos/vis/ChronosDashboardApp.java"

# Compile automated Java headless TCP test
javac -Xlint:all -Werror -cp "${OUT_MAIN}" -d "${OUT_TEST}" \
    "${TEST_DIR}/ChronosJavaClientTest.java"

echo "[OK] Java client + JavaFX Dashboard compiled cleanly."
