#!/usr/bin/env bash
set -euo pipefail

DEST_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/third_party/javafx"
mkdir -p "${DEST_DIR}"

OS_NAME="$(uname -s)"
ARCH_NAME="$(uname -m)"
if [ "${OS_NAME}" = "Darwin" ] && [ "${ARCH_NAME}" = "arm64" ]; then
    CLASSIFIER="mac-aarch64"
elif [ "${OS_NAME}" = "Darwin" ]; then
    CLASSIFIER="mac"
elif [ "${OS_NAME}" = "Linux" ] && [ "${ARCH_NAME}" = "aarch64" ]; then
    CLASSIFIER="linux-aarch64"
else
    CLASSIFIER="linux"
fi

JFX_VER="17.0.13"
BASE_URL="https://repo1.maven.org/maven2/org/openjfx"
CURL_BIN="/usr/bin/curl"
if [ ! -x "${CURL_BIN}" ]; then
    CURL_BIN="curl"
fi

for mod in base graphics controls; do
    JAR_NAME="javafx-${mod}-${JFX_VER}-${CLASSIFIER}.jar"
    if [ ! -f "${DEST_DIR}/${JAR_NAME}" ]; then
        echo "[ChronosRT] Downloading ${JAR_NAME}..."
        "${CURL_BIN}" -sfL "${BASE_URL}/javafx-${mod}/${JFX_VER}/${JAR_NAME}" -o "${DEST_DIR}/${JAR_NAME}"
    else
        echo "[ChronosRT] Found ${JAR_NAME}"
    fi
done
