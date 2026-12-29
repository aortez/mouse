# Mouse Console Firmware (`RP2040-Touch-LCD-1.69`)

Self-contained Zephyr v4.4.2 C firmware and native host simulator for Mouse's
secondary color touch console on the **Waveshare RP2040-Touch-LCD-1.69**
(240×280 RGB565 IPS display, CST816T capacitive touch, QMI8658 6-axis IMU,
GP2 PWM piezo buzzer, USB-CDC NDJSON link).

This directory is intentionally isolated from Mouse's Rust Cargo workspace.

## Features

- **4 swipeable pages** (plus side `PWR` key fallback and 30 s idle return to Face):
  1. **Face & Sentiment**: Expressive animated Mouse character with rounded-bezel mood glow, gaze tracking, IMU tilt lean, tap-to-pet reaction, pickup/bump surprise, and bottom status pill.
  2. **Live Condition & Mini-Radar**: 8-octant LiDAR clearance arcs, front (amber) & rear (cyan) 4-band ToF obstacle/drop indicators, battery voltage/SoC, Pi temperature, and tether status.
  3. **Touch Controls**: Thumb-friendly `STOP`, `UNPLUGGED`, `CRUISE`, and a hold-2s `HOLD: PWR OFF` button with live progress fill.
  4. **Last Thought**: Mood badge + auto-wrapping card for Playtime's latest thought/caption.
- **Hands-free UF2 updates**: Sending `{"cmd":"bootloader"}\n` over USB-CDC reboots directly into the RP2040 `RPI-RP2` UF2 bootloader.
- **Distinct USB identity**: Enumerates as `Mouse` / `Mouse Console 1.69` so it never collides with Mouse's ToF Picos under `/dev/serial/by-id/`.

## Quick Start

```bash
# Run native C unit tests (protocol, touch, IMU, renderer smoke)
make test

# Render PNG previews + 4x3 contact_sheet.png to build-host/previews/
make preview

# Build the Docker toolchain image once, then build Zephyr UF2 (output: build/zephyr/zephyr.uf2)
make image
make build

# Flash onto mounted RPI-RP2 UF2 volume (first flash via physical BOOT+RESET)
make flash

# Subsequent updates: hands-free reboot into BOOTSEL over USB-CDC + mount + flash
make reboot-flash
```

## NDJSON USB-CDC Protocol

Single-line UTF-8 JSON objects terminated with `\n`.

### Host → Console

All fields are optional per line (send full telemetry frames or small deltas):

```json
{"mood":"exploring","pill":"CRUISING","txt":"Checking behind the box","batt_mv":11840,"soc":76,"chg":0,"tether":0,"temp_c":46,"gaze":[40,-15],"f_mm":420,"f_drop":0,"r_mm":290,"r_drop":0,"oct":[680,440,920,1350,310,880,220,520],"ftof":[740,420,460,820],"rtof":[610,290,330,580],"bl":75,"beep":[1320,55],"page":"face"}
```

Commands:
- `{"cmd":"ping"}` → replies with `{"ev":"pong",...}`
- `{"cmd":"bootloader"}` → displays `USB UF2 BOOTLOADER` and reboots to `RPI-RP2`

Moods: `ready`, `happy`, `thinking`, `exploring`, `alert`, `drop`, `charging`, `low_batt`, `sleepy`, `petted`, `surprised`.

### Console → Host

- `{"ev":"boot","fw":"mouse-console-0.1","w":240,"h":280,"imu":true,"imu_addr":107}`
- `{"ev":"pong","ms":...,"mood":"...","page":"...","bl":75,"imu":true}`
- `{"ev":"action","act":"stop"|"unplugged"|"cruise"|"power_off"|"pet","x":...,"y":...,"ms":...}`
- `{"ev":"page","page":"face"|"radar"|"controls"|"thought","ms":...}`
- `{"ev":"imu","ax":...,"ay":...,"az":...,"gx":...,"gy":...,"gz":...,"ms":...}` (~5 Hz while DTR is open)
