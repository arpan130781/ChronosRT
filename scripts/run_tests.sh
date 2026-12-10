#!/usr/bin/env bash
set -euo pipefail

PRESET="${1:-dev}"

ctest --preset "$PRESET"
