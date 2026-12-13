#!/usr/bin/env bash
# Flash the fractal explorer onto the Bit. Overwrites the stock firmware
# (bootloader, partition table, app). Restore with ./restore-stock.sh <backup.bin>.
# --no-stub at default baud: the esptool stub crashes over this board's USB-JTAG.
set -euo pipefail
PORT=${PORT:-/dev/ttyACM0}
B=.pio/build/bit
BOOT_APP0=$(ls ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin)
esptool --chip esp32s3 -p "$PORT" --no-stub write_flash \
  --flash_mode dio --flash_size 16MB \
  0x0 "$B/bootloader.bin" \
  0x8000 "$B/partitions.bin" \
  0xe000 "$BOOT_APP0" \
  0x10000 "$B/firmware.bin"
