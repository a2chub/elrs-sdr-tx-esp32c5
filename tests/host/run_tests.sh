#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/../.." && pwd)"
BUILD_DIR="$ROOT_DIR/tests/host/build"
mkdir -p "$BUILD_DIR"

cc -std=c11 -O2 -Wall -Wextra -Werror \
    -I"$ROOT_DIR/firmware/main/core" \
    "$ROOT_DIR/tests/host/test_all.c" \
    "$ROOT_DIR/firmware/main/core/flrc_codec.c" \
    "$ROOT_DIR/firmware/main/core/flrc_modem.c" \
    "$ROOT_DIR/firmware/main/core/elrs4_ota.c" \
    "$ROOT_DIR/firmware/main/core/txbridge_core.c" \
    -lm \
    -o "$BUILD_DIR/test_all"

"$BUILD_DIR/test_all"
