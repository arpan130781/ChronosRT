#!/usr/bin/env bash
set -euo pipefail

PRESET="${1:-dev}"

cmake --preset "$PRESET"
cmake --build --preset "$PRESET"
