#!/usr/bin/env bash
# Reboot a verified Mouse Console into RP2040 BOOTSEL over USB-CDC, match the
# newly appearing RPI-RP2 device on the same physical USB port, mount it, and flash UF2.

set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
readonly script_dir
readonly artifact=${1:-build/zephyr/zephyr.uf2}
readonly requested_mount=${2:-${UF2_MOUNT:-}}

if [[ ! -f "$artifact" ]]; then
	echo "UF2 artifact not found: $artifact" >&2
	exit 1
fi

# Resolve an unambiguous Mouse Console USB-CDC port (abort if 0 or >1).
console_port=${CONSOLE_PORT:-}
if [[ -z "$console_port" ]]; then
	shopt -s nullglob
	ports=(/dev/serial/by-id/usb-Mouse_Mouse_Console_*)
	case ${#ports[@]} in
		0)
			echo "no Mouse Console USB-CDC port found under /dev/serial/by-id/" >&2
			echo "connect the console or boot into RPI-RP2 manually and use 'make flash UF2_MOUNT=...'" >&2
			exit 1
			;;
		1)
			console_port=${ports[0]}
			;;
		*)
			echo "multiple Mouse Console serial ports found:" >&2
			printf '  %s\n' "${ports[@]}" >&2
			echo "select one with CONSOLE_PORT=/dev/serial/by-id/..." >&2
			exit 1
			;;
	esac
fi

if [[ ! -e "$console_port" ]]; then
	echo "console serial device not found: $console_port" >&2
	exit 1
fi

# Extract physical USB device sysfs prefix (up to the USB device node before ':interface').
usb_device_prefix()
{
	local devpath=$1
	local syspath
	syspath=$(udevadm info --query=path --name="$devpath" 2>/dev/null) || return 1
	if [[ "$syspath" =~ ^(.*/usb[0-9]+/[^/]+(/[0-9]+-[0-9.]+)*)/[0-9]+-[0-9.]+:[0-9]+\.[0-9]+/ ]]; then
		printf '%s\n' "${BASH_REMATCH[1]}"
		return 0
	fi
	return 1
}

expected_usb_prefix=""
if command -v udevadm >/dev/null 2>&1; then
	expected_usb_prefix=$(usb_device_prefix "$console_port" || true)
fi

if [[ -z "$expected_usb_prefix" ]] && [[ -z "$requested_mount" ]]; then
	echo "could not determine USB topology for $console_port; pass UF2_MOUNT=/path/to/RPI-RP2 explicitly" >&2
	exit 1
fi

# Record any already-present RPI-RP2 block devices so we never flash a pre-existing unrelated RP2040.
declare -A pre_existing_devs=()
if command -v lsblk >/dev/null 2>&1; then
	while IFS= read -r dev_rec; do
		if [[ "$dev_rec" =~ ^PATH=\"([^\"]+)\"[[:space:]]+LABEL=\"RPI-RP2\" ]]; then
			pre_existing_devs["${BASH_REMATCH[1]}"]=1
		fi
	done < <(lsblk --paths --pairs --output PATH,LABEL)
fi

echo "sending bootloader command to $console_port"
python3 - "$console_port" <<'PY'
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

# Explicit mount mode: wait for that verified RPI-RP2 mountpoint.
if [[ -n "$requested_mount" ]]; then
	for _ in $(seq 1 24); do
		if "$script_dir/find-uf2-mount.sh" "$requested_mount" >/dev/null 2>&1; then
			exec "$script_dir/flash.sh" "$requested_mount" "$artifact"
		fi
		sleep 0.5
	done
	echo "timed out waiting for verified RPI-RP2 volume at $requested_mount" >&2
	exit 1
fi

# Topology-matched automatic mount: require a newly appearing RPI-RP2 on the exact same USB port.
for _ in $(seq 1 24); do
	matched_dev=""
	matched_mount=""
	match_count=0

	while IFS= read -r dev_rec; do
		if [[ "$dev_rec" =~ ^PATH=\"([^\"]+)\"[[:space:]]+LABEL=\"RPI-RP2\"[[:space:]]+FSTYPE=\"vfat\"[[:space:]]+TYPE=\"part\"[[:space:]]+RM=\"1\"[[:space:]]+MOUNTPOINT=\"([^\"]*)\"$ ]]; then
			cand_dev=${BASH_REMATCH[1]}
			cand_mnt=${BASH_REMATCH[2]}
			if [[ -n "${pre_existing_devs[$cand_dev]:-}" ]]; then
				continue
			fi
			cand_prefix=$(usb_device_prefix "$cand_dev" || true)
			if [[ "$cand_prefix" != "$expected_usb_prefix" ]]; then
				continue
			fi
			props=$(udevadm info --query=property --name="$cand_dev" 2>/dev/null || true)
			grep -qx "ID_BUS=usb" <<<"$props" || continue
			grep -qx "ID_VENDOR=RPI" <<<"$props" || continue
			grep -qx "ID_MODEL=RP2" <<<"$props" || continue
			matched_dev=$cand_dev
			matched_mount=$cand_mnt
			match_count=$((match_count + 1))
		fi
	done < <(lsblk --paths --pairs --output PATH,LABEL,FSTYPE,TYPE,RM,MOUNTPOINT)

	if (( match_count > 1 )); then
		echo "ambiguous RPI-RP2 bootloader devices on USB port $expected_usb_prefix" >&2
		exit 1
	fi

	if (( match_count == 1 )); then
		if [[ -z "$matched_mount" ]]; then
			echo "mounting matched RPI-RP2 device $matched_dev"
			udisksctl mount --no-user-interaction --block-device "$matched_dev" >/dev/null
			matched_mount=$(lsblk -no MOUNTPOINT "$matched_dev" | head -n 1)
		fi
		if [[ -n "$matched_mount" ]] && "$script_dir/find-uf2-mount.sh" "$matched_mount" >/dev/null 2>&1; then
			exec "$script_dir/flash.sh" "$matched_mount" "$artifact"
		fi
	fi

	sleep 0.5
done

echo "timed out waiting for matched RPI-RP2 bootloader on $expected_usb_prefix" >&2
exit 1
