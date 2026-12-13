#!/usr/bin/env bash
# Build one flashable image (bootloader + partitions + boot_app0 + app, offset 0x0)
# for the web flasher: docs/firmware/bit-fractal-explorer.bin + version.json.
# Run after `pio run`.
set -euo pipefail
cd "$(dirname "$0")/.."
B=.pio/build/bit
BOOT_APP0=$(ls ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin)
OUT=docs/firmware/bit-fractal-explorer.bin
mkdir -p docs/firmware
python3 -m esptool --chip esp32s3 merge-bin -o "$OUT" --flash-mode dio --flash-size 16MB \
  0x0 "$B/bootloader.bin" 0x8000 "$B/partitions.bin" 0xe000 "$BOOT_APP0" 0x10000 "$B/firmware.bin"
COMMIT=$(git rev-parse --short HEAD 2>/dev/null || echo local)
SIZE=$(stat -c %s "$OUT")
printf '{"commit":"%s","date":"%s","size":%s}\n' "$COMMIT" "$(date -u +%Y-%m-%d)" "$SIZE" > docs/firmware/version.json
echo "wrote $OUT ($SIZE bytes)"
