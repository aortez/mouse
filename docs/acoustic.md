# Acoustic Recording & Offline Analysis (#25)

Phase 1 workbench for synchronized USB audio capture and offline vibro-acoustic
analysis on Mouse (`hw:CARD=Camera,DEV=0` gimbal USB camera mic and
`hw:CARD=Device,DEV=0` onboard RPi Audio HAT `SSS1629A5`).

Following the [Mouse brain design](brain.md), Phase 1 runs **entirely outside
`moused`** — using existing Pi TCP (`:7420`) and HTTP (`:7421`) streams without
altering daemon wire formats or adding load to the motion control path until
Phase 1 clears its SNR and overhead exit gate.

## Recording format (`mouse.acoustic.recording.v1`)

`scripts/record-acoustic.py` runs on the Pi and writes a private (`0700` /
`umask 0077`) self-contained local trial directory (kept under gitignored
`recordings/acoustic/`). Audio, LiDAR scan payloads, telemetry, and generated
HTML reports may contain personal or environmental data and must never be
committed. By default, existing non-empty trial directories are refused both
before capture and at publish time via non-replacing rename; when `--overwrite`
is passed, bundles are staged in a private temporary directory and swapped in
with backup rollback on failure only after exact frame-count validation succeeds.

```text
recordings/acoustic/<trial>/
  manifest.json      # schema, ALSA device & locked mixer gain, clock conversion, xruns/gaps
  audio.wav          # lossless 48 kHz S16_LE stereo PCM
  telemetry.ndjson   # ordered moused :7420 StreamEvents + 4 Hz :7421 /status snapshots
```

### Clock-domain & causal alignment rules

1. Every audio chunk arrival and incoming `moused` telemetry event is stamped in
   Pi `CLOCK_MONOTONIC` (`*_mono_ns`). `record-acoustic.py` reads full capture
   periods from stream start, estimates sample-0 prior to startup discard, and
   adds the exact discarded sample duration so unaligned `--discard-initial-ms`
   values introduce zero timestamp bias.
2. `moused_epoch_mono_ns` is estimated as `min(arrival_mono_ns - mono_ms * 1e6)`
   across live TCP `telemetry` frames, with `clock_offset_spread_ms` and
   `clock_uncertainty_ms` declared explicitly in `manifest.json`.
3. Offline STFT frames are joined strictly **causally** using floored frame-end
   boundaries (pre-epoch timestamps stay `unaligned`). Both capture time
   (`telemetry.mono_ms <= frame_end_moused_ms`) and Pi monotonic receipt time
   (`arrival_mono_ns <= frame_end_mono_ns`) must be eligible at frame end.
   Wheel telemetry freshness is governed by `--max-telemetry-age-ms` (default
   `500 ms`) and determines wheel-aligned `ok` status; supplementary HTTP
   `/status` snapshots are gated by their receipt timestamp (`<= 1500 ms` old)
   and exclude INA219 readings flagged with `ina219_overflow`.
4. ALSA `overrun`/`xrun` stderr reports (`xrun_events`) and chunk timing gaps
   with suspected sample loss (`gap_events`) mark overlapping frames `xrun_gap`,
   reset spectral-flux history across the discontinuity, and invalidate
   subsequent sample-to-wall alignment (`unaligned`) because lost sample counts
   are unknown without resynchronization.

## Capturing a synchronized clip on the Pi

```sh
python3 scripts/record-acoustic.py \
  --out recordings/acoustic/idle \
  --label idle \
  --duration 5 \
  --device hw:CARD=Camera,DEV=0 \
  --gain-pct 50
```

By default, `record-acoustic.py` requests a 20 ms ALSA period (`--period-time 20000`)
and discards the first `150 ms` (`--discard-initial-ms 150`) to strip the USB
ADC startup DC-pop before anchoring frame 0 in `CLOCK_MONOTONIC`.

### Phase 1 live hardware findings

- **`hw:CARD=Camera,DEV=0` (USB Camera mic, fixed 0 dB gain, `Loudness=off`):**
  Verified live with `0` ALSA xruns and `~6–11 ms` typical clock uncertainty
  (one carpet-pivot trial saw `79 ms` combined clock uncertainty). Against the
  clean stationary baseline (`cam_idle_clean`, 150 ms startup-pop discard,
  clean-frame stats), it cleared `#25`'s `+6 dB` excess SNR exit gate across
  all driving regimes:
  - Rolling & pivots vs. `cam_idle_clean`: `+18.3` to `+20.0 dB` median
    (`+23.0` to `+27.6 dB` p95) excess SNR across `100–6000 Hz`, with a
    distinct `~1078 Hz` motor-load tone.
  - Carpet vs. oak hardwood 180° pivots: `+4.1 dB` higher median mid-band
    (`+5.2 dB` p95) on carpet due to higher scrub torque, while hardwood shifts
    `+1.4 dB` higher median in `6–20 kHz`.
  - Carpet-lip climb (`hardwood -> carpet`, vs. `cam_idle_clean`): resolves
    front and rear axle lip impacts separately — first axle peaked at `+40.1 dB`
    low-band (`3` frames clipped at `0.0 dBFS`), followed `704 ms` later by an
    unclipped `+40.0 dB` rear-axle impulse (matching Mouse's wheelbase at
    `~0.17 m/s`).
  - Gimbal pan/tilt sweeps produce loud transients (`+33.0 dB` clean-frame p95
    in `1.5–6 kHz` vs. `cam_idle_clean`) because the camera mic rides on the
    gimbal, so downstream detectors should gate or discount frames where
    `moused` reports active gimbal movement.
- **`hw:CARD=Device,DEV=0` (RPi Audio HAT `SSS1629A5`):**
  Showed negligible within-trial motion response across all 4 drives using the
  analyzer's `|v| >= 0.01 m/s` wheel-speed threshold (max `|moving - still|`
  mean difference `<= 0.19 dB`, median difference `<= 0.37 dB` across
  `low`/`mid`/`hi` bands) on top of a stationary `15.4 kHz` electrical
  switching carrier (`L-R = +15.1 dB`, `corr = +0.999`), indicating an
  open/disconnected or muted mic input pending physical hardware inspection.

## Analyzing offline (`mouse gym acoustic`)

Run the synthetic DSP + causal-alignment self-test (no hardware required):

```sh
cargo run --locked -- gym acoustic --sim
```

Inspect a single recording bundle (human summary, JSON, per-frame NDJSON
`mouse.acoustic.v1`, or standalone HTML spectrogram viewer):

```sh
cargo run --locked -- gym acoustic --recording recordings/acoustic/idle
cargo run --locked -- gym acoustic --recording recordings/acoustic/drive --baseline recordings/acoustic/idle --ndjson
cargo run --locked -- gym acoustic --recording recordings/acoustic/drive --baseline recordings/acoustic/idle --html > work/drive_spectrogram.html
```

Compare one or more regime recordings against an idle baseline to evaluate the
Phase 1 Exit Gate (bin-wise baseline-subtracted band SNR, narrowband tonality,
and impulse spectral flux):

```sh
cargo run --locked -- gym acoustic --compare \
  recordings/acoustic/idle \
  recordings/acoustic/gimbal \
  recordings/acoustic/floor_drive
```

## Importing into `mouse-brain` (`mouse gym sensors --acoustic`)

`mouse.acoustic.recording.v1` trial directories recorded in the Pi monotonic
clock domain (`clock.domain == "pi_clock_monotonic"`) with a valid
`moused_epoch_mono_ns`, an audio start timestamp, clean bundle-relative
`audio_file`/`telemetry_file` paths, matching WAV metadata, and at least one
complete `1024`-sample frame on or after the daemon epoch can be imported into
the shared causal `mouse-brain` timeline, recorded as `mouse.observations.v1`,
and replayed deterministically through `AcousticWindow` and `AcousticWithImu`.

Unlike the standalone `mouse gym acoustic --ndjson` exporter (`mouse.acoustic.v1`,
default `512`-sample hop with embedded telemetry and baseline deltas), the
`mouse-brain` payload uses a separate schema (**`mouse.acoustic.features.v1`**)
with non-overlapping `1024`-sample frames (`~21.3 ms` at `48 kHz`) and causal
initial-window channel selection. IMU and unposed LiDAR (`integrate_map = false`)
are imported as separate streams on the same timeline; `AcousticWithImu` joins
acoustic and IMU observations strictly causally (enforcing both capture-time and
receipt-time eligibility), while LiDAR remains an independent stream.

Discontinuities and delivery delays are handled conservatively:

- **Recovered delivery delays** (`gap_events` with `sample_loss_suspected: false`)
  raise frame and WAV `available_ms` to at least the recorded `arrival_mono_ns`
  while keeping nominal `captured_ms`.
- **Positioned xruns or suspected sample loss** publish one invalid
  discontinuity frame when a complete `1024`-sample analysis window contains
  the discontinuity (with `available_ms` no earlier than nominal frame
  completion and applicable delivery/discontinuity arrival bounds) and stop
  further STFT frames; discontinuities falling only in an incomplete trailing
  window or at exact EOF emit no invalid frame. `MediaRef::Wav` (stamped with
  raw PCM calibration independent of STFT channel selection) is emitted only
  for the causally aligned prefix `0..cut` at or after the cutoff event's
  arrival time (and `audio_end_mono_ns` when `cut` reaches EOF), and omitted
  if prefix/cutoff arrival timestamps are missing.
- **Unpositioned xruns** (`xruns > xrun_events.len()`) emit an invalid initial
  frame and omit `MediaRef::Wav`. Inconsistent counts (`xrun_events.len() > xruns`)
  and out-of-range event indices (`> wav_frames`) are rejected before output.

Keep private recordings and exported observation streams under `umask 077`,
and place exported `events.ndjson` beside `audio.wav` inside the trial
directory when preserving relative `MediaRef::Wav` paths:

```sh
umask 077
cargo run --locked -- gym sensors --acoustic recordings/acoustic/drive
cargo run --quiet --locked -- gym sensors --acoustic recordings/acoustic/drive --record > recordings/acoustic/drive/events.ndjson
cargo run --quiet --locked -- gym sensors --replay recordings/acoustic/drive/events.ndjson --ndjson > recordings/acoustic/drive/views.ndjson
```

### Standalone feature schema (`mouse.acoustic.v1`)

Each STFT frame (default `1024` samples ≈ `21.3 ms` at 48 kHz, `512`-sample hop
≈ `10.7 ms`, Hann window) computes Hann-window-energy-normalized one-sided
**power per bin** (`sum_k P[k]` equals the Hann-weighted mean-square AC signal
power; not power spectral density per Hz). Summary statistics (`median_bands`,
`p95_bands`, excess SNR, tonality, flux) are aggregated over **clean frames**
(`status != clipped && status != xrun_gap`), omitted from summary JSON when
`frames_clean == 0`, with excluded counts disclosed separately. Standalone
`--channel auto` performs an offline recording-level channel calibration
(`left`/`right`/`mix`, avoiding destructive anti-phase mixing); when comparing
against a baseline (`--baseline` or `--compare`), the baseline locks the
resolved channel across all trials.

| Field | Meaning |
| --- | --- |
| `cursor`, `window_start_ms`, `captured_ms`, `moused_mono_ms`, `clock_uncertainty_ms` | Causal window bounds and clock alignment metadata |
| `status` | `ok`, `clipped`, `xrun_gap`, or `unaligned` |
| `rms_left_dbfs`, `rms_right_dbfs`, `lr_corr`, `lr_balance_db` | Stereo levels, channel correlation, and L/R asymmetry |
| `sub_db`, `low_db`, `mid_db`, `hi_db`, `ultra_db` | Band power in `20–100`, `100–400`, `400–1500`, `1500–6000`, `6000–20000` Hz |
| `peak_hz`, `tonality_db`, `low_mid_peak_hz`, `low_mid_tonality_db` | Dominant narrowband peak and peak-to-median tonality (dB) |
| `spectral_flux` | Positive frame-to-frame log-power onset across `100–6000` Hz (reset to `0` across `xrun_gap` discontinuities) |
| `delta_*_db` | Band log-power ratio relative to the baseline's integrated median-bin band power |
| `excess_100_6000_db`, `excess_peak_hz` | Integrated positive bin-wise excess `max(P_trial[k] - P_base[k], 0)` across `100–6000` Hz and its peak bin (`None` when zero excess) |
| `telemetry` | Causally joined `telemetry_age_ms`, `status_age_ms`, `l_mps`, `r_mps`, `cmd_left_mps`, `cmd_right_mps`, `motion_mode`, `fan_rpm`, `gimbal_pan_deg`, `gimbal_tilt_deg`, `bus_power_w`, `bus_current_a` (omitted when `ina219_overflow` is true), `stall_mask` |

## Live Pi Streaming in `moused` (Phase 2)

`moused` supports live USB audio capture and real-time Hann STFT feature
extraction on the Pi using the exact same preallocated extractor
(`mouse_brain::acoustic::AcousticExtractor`) as the offline `mouse gym sensors
--acoustic` importer. The centered deployment profile selects the chassis
microphones (`hw:CARD=Device,DEV=0`). Original selects the UVC microphone
(`hw:CARD=Camera,DEV=0`). Standalone invocations keep audio off unless
`--acoustic-device DEV` is passed. Example with the original rig:

```sh
moused --daemon --sensor-rig original \
  --listen 0.0.0.0:7420 --http 0.0.0.0:7421 \
  --acoustic-device hw:CARD=Camera,DEV=0 \
  --acoustic-rate 48000 --acoustic-channels 2 \
  --acoustic-gain-pct 50 --acoustic-discard-ms 150
```

- **Zero C dependencies:** Capture streams raw `S16_LE` PCM from `arecord`
  (`20 ms` period / `200 ms` buffer, `LC_ALL=C`) using `libc::poll` over
  non-blocking stdout and stderr in a dedicated worker thread, keeping `moused`
  a static ARM64 musl binary. On Linux, `PR_SET_PDEATHSIG` ensures recorder
  subprocesses exit even if the daemon is killed with `SIGKILL`.
- **Strict isolation & causality:** All FFT computation runs off the hub mutex.
  Startup DC-pop frames (`--acoustic-discard-ms`, default `150 ms`) are dropped
  before anchoring the sample-index clock; capture timestamps reflect actual
  sample indices (separate from receipt `available_ms`) so future IMU packets
  cannot join earlier acoustic windows. ALSA stderr `overrun` messages discard
  ambiguous queued PCM, reset spectral flux, and publish an invalid
  discontinuity frame (`valid: false`); negotiated rate/channel mismatches or
  stalled recorders trigger a clean restart instead of publishing mislabeled
  audio. Map resets anchor the new epoch at the reset request's monotonic time
  so delayed pre-reset acoustic frames are rejected and surfaced via
  `missing_before`.
- **Causal stationary-idle baseline:** A rolling linear-power idle baseline
  (`AcousticBaseline`) updates *only* when the frame is valid, unclipped, fresh
  wheel telemetry confirms zero speed, and the entire captured window falls
  after any wheel motion or gimbal settle period. Frames captured during gimbal
  settling suppress `transient` cues; comparisons are computed before updating
  the baseline, keeping live `delta_*_db` and `transient` cues strictly causal
  and observational.
- **Surfaces:**
  - `GET /perception` (`mouse perception`): includes the active mic (`camera_mic`
    or `chassis_mic`) in `sensors[]` and the newest acoustic reading in
    `acoustic` only when it is valid and unclipped (omitted when the newest
    reading is invalid or clipped, matching `AcousticWindow`).
  - TCP `:7420` stream: broadcasts `StreamEvent::Acoustic` (`type: "acoustic"`).
  - `GET /status` & `GET /devices`: exposes frame/clip/xrun counters, EMA/peak
    DSP time in microseconds, and baseline readiness.
  - `GET /metrics`: exports `mouse_acoustic_*` Prometheus metrics (including
    `mouse_acoustic_dsp_microseconds` for Pi 5 overhead benchmarking).
