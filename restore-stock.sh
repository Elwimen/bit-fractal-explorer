#!/usr/bin/env bash
# Put the stock CircuitMess firmware back from a flash dump (starts at 0x0).
# Usage: ./restore-stock.sh my-bit-backup.bin   (a full flash dump made with esptool read-flash)
set -euo pipefail
PORT=${PORT:-/dev/ttyACM0}
IMG=${1:?backup image}
esptool --chip esp32s3 -p "$PORT" --no-stub write_flash 0x0 "$IMG"
