#!/usr/bin/env bash
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "$PROJECT_DIR/.." && pwd)"

PIO="${PIO:-$HOME/.platformio/penv/bin/pio}"
PLATFORMIO_CORE_DIR="${PLATFORMIO_CORE_DIR:-$WORKSPACE_DIR/.pio-core}"
UV_CACHE_DIR="${UV_CACHE_DIR:-$PROJECT_DIR/.uv-cache}"
PYTHON="${PYTHON:-$PLATFORMIO_CORE_DIR/penv/bin/python}"
ESPTOOL="${ESPTOOL:-$PLATFORMIO_CORE_DIR/packages/tool-esptoolpy/esptool.py}"
PORT_FILTER="${PORT_FILTER:-vid=0x303a}"
CHUNK_SIZE="${CHUNK_SIZE:-32768}"
CHUNK_DIR="$PROJECT_DIR/.pio/build/main_mcu/flash_chunks"

export PLATFORMIO_CORE_DIR
export UV_CACHE_DIR

cd "$PROJECT_DIR"

"$PIO" run

mkdir -p "$CHUNK_DIR"
rm -f "$CHUNK_DIR"/chunk_*
split -b "$CHUNK_SIZE" -d -a 2 .pio/build/main_mcu/firmware.bin "$CHUNK_DIR/chunk_"

flash_small() {
  local offset="$1"
  local image="$2"

  "$PYTHON" "$ESPTOOL" \
    --chip esp32c5 \
    --port-filter "$PORT_FILTER" \
    --connect-attempts 20 \
    --baud 115200 \
    --before usb-reset \
    --after no-reset \
    --no-stub \
    write-flash \
    --no-progress \
    --no-compress \
    --flash-mode qio \
    --flash-freq 80m \
    --flash-size 16MB \
    "$offset" "$image"
}

flash_small 0x2000 .pio/build/main_mcu/bootloader.bin
flash_small 0x8000 .pio/build/main_mcu/partitions.bin

for chunk in "$CHUNK_DIR"/chunk_*; do
  index="${chunk##*_}"
  offset=$((0x10000 + CHUNK_SIZE * 10#$index))
  ok=0

  for attempt in 1 2 3 4 5; do
    printf 'Flashing %s at 0x%06x (attempt %s)\n' "$chunk" "$offset" "$attempt"
    if flash_small "$offset" "$chunk"; then
      ok=1
      break
    fi
    sleep 1
  done

  if [ "$ok" -ne 1 ]; then
    printf 'Failed to flash %s at 0x%06x\n' "$chunk" "$offset" >&2
    exit 1
  fi
done

"$PYTHON" "$ESPTOOL" \
  --chip esp32c5 \
  --port-filter "$PORT_FILTER" \
  --connect-attempts 20 \
  --baud 115200 \
  --before usb-reset \
  --after hard-reset \
  run
