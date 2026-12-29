#!/usr/bin/env bash
# Reboot a running Mouse Console into RP2040 BOOTSEL over USB-CDC, mount RPI-RP2, and flash UF2.

set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
readonly script_dir
readonly artifact=${1:-build/zephyr/zephyr.uf2}

if [[ ! -f "$artifact" ]]; then
	echo "UF2 artifact not found: $artifact" >&2
	exit 1
fi

shopt -s nullglob
ports=(/dev/serial/by-id/usb-Mouse_Mouse_Console_*)
if (( ${#ports[@]} == 1 )); then
	echo "sending bootloader command to ${ports[0]}"
	python3 - "${ports[0]}" <<'PY'
import sys, time
try:
    import serial
    with serial.Serial(sys.argv[1], 115200, timeout=0.5) as ser:
        ser.dtr = True
        time.sleep(0.1)
        ser.write(b'{"cmd":"bootloader"}\n')
        ser.flush()
except ImportError:
    with open(sys.argv[1], "wb", buffering=0) as fp:
        fp.write(b'{"cmd":"bootloader"}\n')
PY
fi

for _ in $(seq 1 20); do
	if "$script_dir/find-uf2-mount.sh" >/dev/null 2>&1; then
		exec "$script_dir/flash.sh" "" "$artifact"
	fi
	"$script_dir/mount-uf2-volume.sh" >/dev/null 2>&1 || true
	sleep 0.5
done

echo "timed out waiting for RPI-RP2 UF2 volume" >&2
exit 1
