#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-central}"

if [[ "$TARGET" != "central" && "$TARGET" != "peripheral" ]]; then
  echo "Usage: $0 [central|peripheral]" >&2
  exit 1
fi

UF2="$ROOT_DIR/build/${TARGET}.uf2"
if [[ ! -f "$UF2" ]]; then
  echo "Missing firmware image: $UF2" >&2
  echo "Run ./scripts/build.sh first." >&2
  exit 1
fi

MOUNT_POINT=""
for candidate in /Volumes/RPI-RP2 /Volumes/RPI-RP2040 /Volumes/USB; do
  if [[ -d "$candidate" ]]; then
    MOUNT_POINT="$candidate"
    break
  fi
done

if [[ -z "$MOUNT_POINT" ]]; then
  echo "No Pico bootloader drive was detected."
  echo "Hold BOOTSEL on the board and connect it via USB, then try again."
  exit 1
fi

cp "$UF2" "$MOUNT_POINT/"
echo "Flashed $TARGET firmware to $MOUNT_POINT"
