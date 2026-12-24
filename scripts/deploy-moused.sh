#!/usr/bin/env bash
# Cross-compile static ARM64 moused + mouse-motion and deploy moused.service to a Pi rover.
# Usage: scripts/deploy-moused.sh USER@HOST [--no-enable]
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "Usage: $0 USER@HOST [--no-enable]" >&2
  exit 2
fi

TARGET="$1"
ENABLE_SERVICE=1
if [ "${2:-}" = "--no-enable" ]; then
  ENABLE_SERVICE=0
fi

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO_ROOT"

echo "Building static ARM64 (aarch64-unknown-linux-musl) moused + mouse-motion..."
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=aarch64-linux-gnu-gcc \
  cargo build --locked --release --target aarch64-unknown-linux-musl -p moused -p mouse-motion

MOUSED_BIN="target/aarch64-unknown-linux-musl/release/moused"
MOTION_BIN="target/aarch64-unknown-linux-musl/release/mouse-motion"

echo "Discovering remote user and home on ${TARGET}..."
read -r REMOTE_USER REMOTE_HOME < <(ssh -o BatchMode=yes "$TARGET" 'printf "%s %s\n" "$(id -un)" "$HOME"')

echo "Staging binaries and scripts to ${TARGET}:~/.local/bin/..."
ssh -o BatchMode=yes "$TARGET" 'mkdir -p ~/.local/bin ~/.local/state/mouse'
scp -q "$MOUSED_BIN" "${TARGET}:~/.local/bin/moused.new"
scp -q "$MOTION_BIN" "${TARGET}:~/.local/bin/mouse-motion.new"
scp -q "scripts/step_guard.py" "${TARGET}:~/.local/bin/step_guard.py.new"

UNIT_CONTENT="$(sed -e "s|__MOUSE_USER__|${REMOTE_USER}|g" -e "s|__MOUSE_HOME__|${REMOTE_HOME}|g" deploy/moused.service)"
JOURNALD_CONTENT="$(cat deploy/mouse-journald.conf)"
WIFI_PS_CONTENT="$(cat deploy/mouse-wifi-powersave.service)"
CPU_GOV_CONTENT="$(cat deploy/mouse-cpu-governor.service)"
UDEV_RULES_CONTENT="$(cat deploy/99-mouse-devices.rules)"

ssh -o BatchMode=yes "$TARGET" "ENABLE_SERVICE=${ENABLE_SERVICE} bash -s" <<EOF
set -euo pipefail
chmod 755 ~/.local/bin/moused.new ~/.local/bin/mouse-motion.new ~/.local/bin/step_guard.py.new
mv ~/.local/bin/moused.new ~/.local/bin/moused
mv ~/.local/bin/mouse-motion.new ~/.local/bin/mouse-motion
mv ~/.local/bin/step_guard.py.new ~/.local/bin/step_guard.py

sudo mkdir -p /etc/systemd/journald.conf.d
cat <<'JCONF' | sudo tee /etc/systemd/journald.conf.d/mouse.conf.new >/dev/null
${JOURNALD_CONTENT}
JCONF
if ! sudo cmp -s /etc/systemd/journald.conf.d/mouse.conf /etc/systemd/journald.conf.d/mouse.conf.new 2>/dev/null; then
  sudo mv /etc/systemd/journald.conf.d/mouse.conf.new /etc/systemd/journald.conf.d/mouse.conf
  sudo systemctl reload-or-restart systemd-journald
else
  sudo rm -f /etc/systemd/journald.conf.d/mouse.conf.new
fi

cat <<'UDEV' | sudo tee /etc/udev/rules.d/99-mouse-devices.rules.new >/dev/null
${UDEV_RULES_CONTENT}
UDEV
UDEV_UPDATED=0
if ! sudo cmp -s /etc/udev/rules.d/99-mouse-devices.rules /etc/udev/rules.d/99-mouse-devices.rules.new 2>/dev/null; then
  sudo mv /etc/udev/rules.d/99-mouse-devices.rules.new /etc/udev/rules.d/99-mouse-devices.rules
  UDEV_UPDATED=1
else
  sudo rm -f /etc/udev/rules.d/99-mouse-devices.rules.new
fi
if [ "\${UDEV_UPDATED}" = "1" ] || [ ! -e /dev/mouse-lidar ] || [ ! -e /dev/mouse-camera ]; then
  sudo udevadm control --reload-rules
  sudo udevadm trigger --subsystem-match=tty --subsystem-match=video4linux
  sudo udevadm settle --timeout=5 || true
fi
if [ "\${ENABLE_SERVICE}" = "1" ]; then
  if [ ! -e /dev/mouse-lidar ]; then
    # Wake moused if it is currently in low-power standby (USB VBUS gated off).
    curl -fsS -m 2 -X POST http://127.0.0.1:7421/wake >/dev/null 2>&1 || true
    for p in /sys/bus/usb/devices/*-0:1.0/usb*-port*/disable; do
      [ -e "\$p" ] && [ "\$(cat "\$p" 2>/dev/null || echo 0)" = "1" ] && echo 0 | sudo tee "\$p" >/dev/null 2>&1 || true
    done
    for _ in 1 2 3 4 5 6 7 8 9 10; do
      [ -e /dev/mouse-lidar ] && break
      sleep 0.5
    done
  fi
  if [ ! -e /dev/mouse-lidar ]; then
    echo "ERROR: /dev/mouse-lidar symlink did not materialize after udevadm trigger" >&2
    ls -l /dev/ttyUSB* /dev/ttyACM* /dev/mouse-* 2>/dev/null || true
    exit 1
  fi
  ls -l /dev/mouse-lidar
  if [ -e /dev/mouse-camera ]; then
    ls -l /dev/mouse-camera
  else
    echo "WARN: /dev/mouse-camera not present (camera will stay offline until attached)" >&2
  fi
fi

sudo tee /etc/systemd/system/mouse-wifi-powersave.service >/dev/null <<'WUNIT'
${WIFI_PS_CONTENT}
WUNIT

sudo tee /etc/systemd/system/mouse-cpu-governor.service >/dev/null <<'GUNIT'
${CPU_GOV_CONTENT}
GUNIT

sudo tee /etc/systemd/system/moused.service >/dev/null <<'UNIT'
${UNIT_CONTENT}
UNIT
sudo systemctl daemon-reload

if [ "\${ENABLE_SERVICE}" = "1" ]; then
  if [ -x /sbin/iw ] || [ -x /usr/sbin/iw ]; then
    sudo systemctl enable mouse-wifi-powersave.service || true
    sudo systemctl start mouse-wifi-powersave.service || true
  fi
  sudo systemctl enable mouse-cpu-governor.service || true
  sudo systemctl start mouse-cpu-governor.service || true
  if systemctl is-enabled --quiet rasprover.service 2>/dev/null; then
    sudo systemctl disable rasprover.service
  fi
  if systemctl is-active --quiet rasprover.service 2>/dev/null; then
    sudo systemctl stop rasprover.service
  fi
  sudo systemctl enable moused.service
  sudo systemctl restart moused.service
  sleep 1.2
  systemctl is-active moused.service
  curl -fsS http://127.0.0.1:7421/health
  echo ""
else
  echo "Installed binaries and unit without changing active service (--no-enable)."
fi
EOF
