#!/usr/bin/env bash
# Run from the checkout with Mouse parked and no competing live session.
set -euo pipefail
if [[ $# != 1 || -z $1 || $1 == -* ]]; then
    echo "Usage: scripts/record-baseline.sh [USER@]HOST" >&2
    exit 2
fi
cd "$(dirname "$0")/.."
target=aarch64-unknown-linux-musl
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=aarch64-linux-gnu-gcc \
    cargo build --locked --release --target "$target" -p moused
cargo build --locked -p mouse
binary="${CARGO_TARGET_DIR:-target}/$target/release/moused"
analyzer="${CARGO_TARGET_DIR:-target}/debug/mouse"

umask 077
mkdir -p recordings
run=$(mktemp -d "recordings/parked-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
echo "Recording in $run" >&2
sha256sum "$binary" > "$run/recorder.sha256"
# Keep all capture I/O local to the Pi until the stock app has resumed.
# The pipe closes on the Pi even if the connection to the host fails.
ssh -4 -T -o BatchMode=yes -o ConnectTimeout=5 "$1" '
    set -eu
    umask 077
    tmp=$(mktemp -d)
    cleanup() {
        rm -f "$tmp/moused" "$tmp/data"
        rmdir "$tmp"
    }
    trap cleanup EXIT
    cat > "$tmp/moused"
    chmod 700 "$tmp/moused"
    unit=rasprover.service
    pid=$(systemctl show "$unit" --property MainPID --value)
    check_app() {
        systemctl is-active --quiet "$unit"
        test "$pid" -gt 1
        test "$pid" = "$(systemctl show "$unit" --property MainPID --value)"
        case "$(ps -o state= -p "$pid")" in S|R) ;; *) exit 1 ;; esac
        curl -fsS --max-time 4 -o /dev/null http://127.0.0.1:5000/
    }
    check_app
    if pgrep -x moused >/dev/null; then
        echo "Another moused session is active" >&2
        exit 1
    fi
    if ! test -r /dev/ttyAMA0 || ! test -r /dev/ttyUSB0; then
        echo "Cannot read both ESP32 and LiDAR serial devices" >&2
        exit 1
    fi
    status=0
    sleep 15 | "$tmp/moused" --stdio --pause-service "$unit" > "$tmp/data" || status=$?
    # Recover if the recorder was killed before its normal SIGCONT cleanup.
    if [ "$(systemctl show "$unit" --property MainPID --value)" = "$pid" ] &&
       [ "$(ps -o state= -p "$pid")" = T ]; then
        kill -CONT "$pid"
    fi
    check_app
    echo "Stock service PID $pid responding after capture" >&2
    test "$status" -eq 0
    cat "$tmp/data"
' < "$binary" > "$run/stream.partial"
mv "$run/stream.partial" "$run/stream.ndjson"
status=0
"$analyzer" gym motion-baseline --recording "$run/stream.ndjson" --json > "$run/report.json" || status=$?
(cd "$run" && sha256sum stream.ndjson recorder.sha256 report.json > SHA256SUMS)
if [[ $status -lt 2 ]]; then
    "$analyzer" gym motion-baseline --recording "$run/stream.ndjson"
fi
exit "$status"
