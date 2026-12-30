# Mouse Console Firmware (`RP2040-Touch-LCD-1.69`)

Self-contained Zephyr v4.4.2 C firmware and native host simulator for Mouse's
secondary color touch console on the **Waveshare RP2040-Touch-LCD-1.69**
(240×280 RGB565 IPS display, CST816T capacitive touch, QMI8658 6-axis IMU,
GP2 PWM piezo buzzer, USB-CDC NDJSON link).

This directory is intentionally isolated from Mouse's Rust Cargo workspace.

## Features

- **6 swipeable pages** (plus side `PWR` key fallback and 30 s idle return to Face; Canvas holds while host-linked with an active image):
  1. **Face & Sentiment**: Expressive animated Mouse character with rounded-bezel mood glow, gaze tracking, gyro-stabilized IMU roll/pitch parallax, tap-to-pet squeak & blush, and lift/bump surprise.
  2. **Live Condition & Mini-Radar**: 8-octant LiDAR clearance arcs, front (amber) & rear (cyan) 4-band ToF obstacle/drop indicators, battery voltage/SoC, Pi temperature, and tether status.
  3. **Touch Controls**: Thumb-friendly `STOP`, `UNPLUGGED`, `CRUISE`, and a hold-2s `HOLD: PWR OFF` button with live progress fill and honest TX status feedback.
  4. **Last Thought**: Mood badge + auto-wrapping card for Playtime's latest thought/caption (tap card to hear Mouse babble the thought!).
  5. **IMU Lab**: Avionics-style tilting artificial horizon (`P:` / `R:` + yaw-rate bar + gyro `CAL` lock indicator), 48-sample scrolling 250 Hz vibration seismograph, surface classifier (`STILL` / `SMOOTH` / `ROUGH`), and directional bump / lift banner.
  6. **Color Canvas (`canvas`, `mouse-console-0.3`)**: Double-buffered `104×104` 16-color RGB565 indexed frame blitted crisp 2× (`208×208` at `(16, 40)`) for live navigation maps, world-locked survey compasses, and quantized `/scratch` sketches, with safety-priority footer (`POWERING OFF` > `LIFTED!` > `FRONT/REAR DROP!` > local IMU lift/error toast > subtitle > battery).
- **250 Hz QMI8658 fixed-point DSP thread (`imu_filter.c` + `i2c1_recover.c`)**: QMI8658 configured at 448 Hz 6-DoF ODR (fresh every 4 ms poll), validated stationary auto-zeroing gyro bias, 3D normalized gravity-vector complementary filter (~99.2%/0.8% gyro/accel, gimbal-lock-free), ~2.5 Hz high-pass vibration RMS, directional impact detection (`front`/`rear`/`left`/`right`/`vert` up to 8 g), sustained low-g lift detection, and automatic RP2040 `I2C1` hardware bus recovery (SCL clock-out, conditional CST816T reset, `I2C1` silicon reset) registered with Zephyr's `i2c_dw` driver.
- **Dual-mode piezo audio engine (`GP2`)**:
  - **200 Hz modulated voice synth** (`voice_synth.c`): pitch glides, vibrato, duty-cycle envelopes, built-in Mouse voices (`squeak`, `happy`, `curious`, `thinking`, `whoa`, `alert`, `uh_oh`, `sleepy`, `charging`, `boot`, `error`, `tick`), procedural text-to-babble (`speak`), and raw `chirp` parameters.
  - **62.5 kHz ultrasonic PWM-DAC** (`chiptune.c` + `mod_player.c`): 1-channel loud C64 arpeggio (`arp`), 4-channel NES polyphonic (`poly`), and a standard 4-channel Amiga ProTracker `M.K.` `.MOD` player (`mod`, ~8.7% Core-0 CPU) with piezo high-pass pre-emphasis and soft-clipping. Swap in any 4-channel `.mod` file with `./scripts/embed-mod.py song.mod src/mod_demo_data.h`.
- **Hands-free UF2 updates**: Sending `{"cmd":"bootloader"}\n` over USB-CDC reboots directly into the RP2040 `RPI-RP2` UF2 bootloader; `make reboot-flash` matches the exact USB port topology before flashing.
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

Commands & audio keys:
- `{"cmd":"ping"}` → replies with `{"ev":"pong",...,"fw":"mouse-console-0.3","esc":true,"canvas":true,"cw":104,"ch":104,"audio_cpu_pct10":...}`
- `{"cmd":"diag"}` → replies with `{"ev":"diag",...}` (`I2C1` read/error/recovery counters, hardware bus status, SDA/SCL levels, touch event count)
- `{"cmd":"bootloader"}` → displays `USB UF2 BOOTLOADER` and reboots to `RPI-RP2`
- `{"shutdown":true|false}` → explicit highest-priority shutdown warning state (rendered as `POWERING OFF` even on the Canvas page)
- **Color Canvas streaming (`104×104` 4-bit indexed, high-nibble-first, 5,408 decoded bytes)**:
  - `{"cmd":"canvas_begin","id":<u32>,"w":104,"h":104,"pal":"<64 hex chars = 16x RGB565 big-endian uint16>","title":"<=23 ASCII","sub":"<=27 ASCII"}`
  - `{"cmd":"canvas_chunk","id":<u32>,"off":<exact sequential decoded byte offset>,"rle":"<base64 PackBits RLE>","ack":true|false}` (`ack:true` requests a flow-control checkpoint `ev:"canvas_ack"` before sending the next window)
  - `{"cmd":"canvas_commit","id":<u32>,"show":true|false}` → atomically swaps staging to active slot and emits `ev:"canvas"` with the confirmed post-commit `page` (never cancels active touch, deferred `STOP` taps, or user page swipes since `canvas_begin`)
  - `{"cmd":"canvas_clear"}` → clears both slots and returns from `canvas` to `face` (idempotent; also sent on capable reconnect when host has no active canvas, and automatically cleared after prolonged link loss)
- `{"voice":"squeak"|"happy"|"curious"|"thinking"|"whoa"|"alert"|"uh_oh"|"sleepy"|"charging"|"boot"|"error"|"tick"}`
- `{"speak":"Found a cozy box!"}` → deterministic Mouse/R2-D2 babble (inflected by `?`/`!`/`.`)
- `{"chirp":[start_hz,end_hz,dur_ms,duty_pct,vib_hz,vib_pct]}` → raw single-syllable sweep
- `{"song":"arp"|"poly"|"mod"|"stop"}` → 1-ch C64 arp, 4-ch NES poly, or 4-ch ProTracker `.MOD`
- `{"vol":0..100}` → master piezo volume (`0` mutes)

Moods: `ready`, `happy`, `thinking`, `exploring`, `alert`, `drop`, `charging`, `low_batt`, `sleepy`, `petted`, `surprised`.

### Console → Host

- `{"ev":"boot","fw":"mouse-console-0.3","w":240,"h":280,"imu":true,"imu_addr":107,"esc":true,"canvas":true,"cw":104,"ch":104}`
- `{"ev":"pong","ms":...,"fw":"mouse-console-0.3","mood":"...","page":"...","bl":75,"imu":true,"esc":true,"canvas":true,"cw":104,"ch":104,"audio_cpu_pct10":...}`
- `{"ev":"action","act":"stop"|"unplugged"|"cruise"|"power_off"|"pet","x":...,"y":...,"ms":...}`
- `{"ev":"page","page":"face"|"radar"|"controls"|"thought"|"imu"|"canvas","ms":...}`
- `{"ev":"canvas_ack","id":<u32>,"off":<u32>,"ok":true|false,"ms":...}` (medium-priority flow-control checkpoint ACK)
- `{"ev":"canvas","id":<u32>,"ok":true|false,"page":"...","ms":...}` (medium-priority commit ACK carrying confirmed post-commit page)
- `{"ev":"imu","p":...,"r":...,"yr":...,"vib":...,"surf":"still"|"smooth"|"rough"|"bump"|"lifted","cal":true,"ax":...,"ay":...,"az":...,"gx":...,"gy":...,"gz":...,"ms":...}` (~5 Hz fresh samples while DTR is open)
- `{"ev":"bump","dir":"front"|"rear"|"left"|"right"|"vert","mg":...,"ms":...}` (medium-priority impact event — cannot starve control actions)
- `{"ev":"lift","ms":...}` (medium-priority pickup/freefall event — cannot starve control actions)
