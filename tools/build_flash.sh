#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
FW_DIR="$ROOT_DIR/firmware"
PORT="/dev/cu.usbmodem112401"
DO_FLASH=1

while [[ $# -gt 0 ]]; do
    case "$1" in
        --port) PORT="$2"; shift 2 ;;
        --build-only) DO_FLASH=0; shift ;;
        *) echo "Unknown arg: $1" >&2; exit 1 ;;
    esac
done

export IDF_PATH="${IDF_PATH:-$HOME/.platformio/packages/framework-espidf}"
export ESP_ROM_ELF_DIR="${ESP_ROM_ELF_DIR:-$HOME/.platformio/packages/tool-esp-rom-elfs}"
export IDF_COMPONENT_MANAGER=0
export PATH="$HOME/.platformio/packages/toolchain-riscv32-esp/bin:$HOME/.platformio/packages/tool-cmake/bin:$HOME/.platformio/packages/tool-ninja:$PATH"

# Prepare dedicated venv for idf.py if missing (uses uv)
IDF_VENV="$ROOT_DIR/.venv-idf"
if [[ ! -x "$IDF_VENV/bin/python" ]]; then
    uv venv "$IDF_VENV" --python 3.12
    uv pip install --python "$IDF_VENV/bin/python" -r "$IDF_PATH/tools/requirements/requirements.core.txt"
fi
export IDF_PYTHON_ENV_PATH="$IDF_VENV"
export PATH="$IDF_VENV/bin:$PATH"

cd "$FW_DIR"
cmake -G Ninja -B build -S . \
    -DIDF_TARGET=esp32c5 \
    -DPYTHON="$IDF_VENV/bin/python" \
    -DPYTHON_DEPS_CHECKED=1 \
    -DSDKCONFIG="$FW_DIR/sdkconfig"
cmake --build build

if [[ "$DO_FLASH" -eq 1 ]]; then
    echo "Flashing ESP32-C5 on $PORT..."
    "$IDF_VENV/bin/python" -m esptool --chip esp32c5 --port "$PORT" --baud 460800 \
        write-flash --flash-mode dio --flash-freq 80m --flash-size 4MB \
        0x2000 build/bootloader/bootloader.bin \
        0x8000 build/partition_table/partition-table.bin \
        0x10000 build/elrs_sdr_tx_c5.bin
fi
