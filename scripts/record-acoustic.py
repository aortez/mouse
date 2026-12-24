#!/usr/bin/env python3
"""Record time-aligned USB audio + moused telemetry for Phase 1 acoustic analysis (#25).

Captures lossless 16-bit PCM WAV directly from an ALSA capture device (default:
USB camera mic `hw:CARD=Camera,DEV=0` @ 48 kHz stereo; also supports the RPi
Audio HAT `hw:CARD=Device,DEV=0`) while simultaneously recording `moused`'s
live TCP (:7420) NDJSON stream and periodic HTTP (:7421) `/status` snapshots.

Follows `docs/brain.md` observation & clock-domain hygiene:
- Records Pi `CLOCK_MONOTONIC` timestamps for every audio chunk arrival and
  every incoming telemetry event, alongside `moused`'s own `mono_ms` domain.
- Declares the estimated clock conversion (`moused_epoch_mono_ns`) and measured
  latency spread (`clock_uncertainty_ms`) explicitly in `manifest.json`.
- Records ALSA card metadata, locked capture gain (`amixer`), and any detected
  ALSA xruns or chunk timing gaps instead of silently hiding missing samples.
- Keeps private host fields (such as LAN IPv4 addresses) out of the recording.

Usage on the Pi:
  python3 scripts/record-acoustic.py --out recordings/acoustic/idle --label idle --duration 5
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
import wave
from pathlib import Path
from typing import Any

SCHEMA_VERSION = "mouse.acoustic.recording.v1"


def parse_card_name(device: str) -> str | None:
    m = re.search(r"CARD=([^,]+)", device)
    if m:
        return m.group(1)
    m = re.search(r"hw:(\d+)", device)
    if m:
        return m.group(1)
    return None


def inspect_alsa_card(card: str | None) -> dict[str, Any]:
    info: dict[str, Any] = {"card": card, "description": None, "mixer_controls": None}
    if not card:
        return info
    try:
        cards_txt = Path("/proc/asound/cards").read_text(encoding="utf-8", errors="replace")
        for line in cards_txt.splitlines():
            if f"[{card}" in line or line.strip().startswith(f"{card} "):
                info["description"] = line.strip()
                break
    except OSError:
        pass
    try:
        res = subprocess.run(
            ["amixer", "-c", card, "sget", "Mic"],
            capture_output=True,
            text=True,
            timeout=3,
        )
        if res.returncode == 0:
            info["mixer_controls"] = res.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return info


def set_fixed_mic_gain(card: str | None, gain_pct: int | None) -> dict[str, Any]:
    result: dict[str, Any] = {"requested_gain_pct": gain_pct, "applied": False, "error": None}
    if gain_pct is None or not card:
        return result
    pct = max(0, min(100, gain_pct))
    try:
        res = subprocess.run(
            ["amixer", "-c", card, "sset", "Mic", f"{pct}%", "cap"],
            capture_output=True,
            text=True,
            timeout=3,
        )
        if res.returncode == 0:
            result["applied"] = True
        else:
            result["error"] = res.stderr.strip() or res.stdout.strip()
    except (OSError, subprocess.SubprocessError) as exc:
        result["error"] = str(exc)
    return result


class TelemetryCollector:
    """Non-blocking collector for moused TCP :7420 NDJSON events + HTTP :7421 /status."""

    def __init__(self, tcp_addr: str, http_url: str, out_path: Path, status_hz: float = 4.0):
        self.tcp_addr = tcp_addr
        self.http_url = http_url.rstrip("/")
        self.out_path = out_path
        self.status_period_s = 1.0 / max(0.5, status_hz)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._fp = out_path.open("w", encoding="utf-8")
        self._cursor = 0
        self.tcp_connected = False
        self.tcp_errors: list[str] = []
        self.status_errors: list[str] = []
        self.events_written = 0
        self.telemetry_frames = 0
        self.status_snapshots = 0
        self._clock_offsets_ns: list[int] = []
        self._http_clock_offsets_ns: list[int] = []
        self._threads: list[threading.Thread] = []

    def start(self) -> None:
        t_tcp = threading.Thread(target=self._run_tcp, name="moused-tcp", daemon=True)
        t_http = threading.Thread(target=self._run_http, name="moused-http", daemon=True)
        self._threads = [t_tcp, t_http]
        t_tcp.start()
        t_http.start()

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2.0)
        with self._lock:
            self._fp.flush()
            self._fp.close()

    def _write_record(self, rec: dict[str, Any]) -> None:
        with self._lock:
            self._cursor += 1
            rec["cursor"] = self._cursor
            self._fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
            self.events_written += 1

    def _record_clock_sample(
        self, arrival_mono_ns: int, moused_mono_ms: Any, *, fallback: bool = False
    ) -> None:
        if isinstance(moused_mono_ms, int) and moused_mono_ms >= 0:
            offset_ns = arrival_mono_ns - (moused_mono_ms * 1_000_000)
            with self._lock:
                if fallback:
                    self._http_clock_offsets_ns.append(offset_ns)
                else:
                    self._clock_offsets_ns.append(offset_ns)

    def _run_tcp(self) -> None:
        host, _, port_s = self.tcp_addr.rpartition(":")
        port = int(port_s) if port_s else 7420
        host = host or "127.0.0.1"
        while not self._stop.is_set():
            sock: socket.socket | None = None
            try:
                sock = socket.create_connection((host, port), timeout=1.5)
                sock.settimeout(0.25)
                self.tcp_connected = True
                buf = b""
                while not self._stop.is_set():
                    try:
                        chunk = sock.recv(8192)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    arrival_ns = time.monotonic_ns()
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        line = line.strip()
                        if not line:
                            continue
                        try:
                            ev = json.loads(line.decode("utf-8"))
                        except (UnicodeDecodeError, json.JSONDecodeError):
                            continue
                        ev_type = ev.get("type")
                        if ev_type == "telemetry":
                            self.telemetry_frames += 1
                            self._record_clock_sample(arrival_ns, ev.get("mono_ms"))
                        self._write_record(
                            {
                                "kind": "stream_event",
                                "arrival_mono_ns": arrival_ns,
                                "event": ev,
                            }
                        )
            except OSError as exc:
                self.tcp_errors.append(str(exc))
                self._stop.wait(0.25)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _run_http(self) -> None:
        url = f"{self.http_url}/status"
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                with urllib.request.urlopen(url, timeout=1.0) as resp:
                    raw = resp.read()
                arrival_ns = time.monotonic_ns()
                st = json.loads(raw.decode("utf-8"))
                motion = st.get("motion") or {}
                power = st.get("power") or {}
                esp32 = st.get("esp32") or {}
                host = st.get("host") or {}
                fan = host.get("fan") or {}
                gimbal = motion.get("gimbal") or {}
                moused_ms = power.get("last_mono_ms")
                self._record_clock_sample(arrival_ns, moused_ms, fallback=True)
                self.status_snapshots += 1
                self._write_record(
                    {
                        "kind": "status_snapshot",
                        "arrival_mono_ns": arrival_ns,
                        "power_last_mono_ms": moused_ms,
                        "telemetry_age_ms": motion.get("telemetry_age_ms"),
                        "motion_mode": motion.get("mode"),
                        "cmd_left_mps": motion.get("cmd_left_mps"),
                        "cmd_right_mps": motion.get("cmd_right_mps"),
                        "gimbal_pan_deg": gimbal.get("pan_deg"),
                        "gimbal_tilt_deg": gimbal.get("tilt_deg"),
                        "fan_rpm": fan.get("rpm"),
                        "fan_pwm": fan.get("pwm"),
                        "cpu_temp_c": host.get("cpu_temp_c"),
                        "cpu_freq_mhz": host.get("cpu_freq_mhz"),
                        "power_state": power.get("state"),
                        "tether_state": power.get("tether_state"),
                        "v_volts": power.get("v_volts"),
                        "current_a": esp32.get("current_a"),
                        "power_w": esp32.get("power_w"),
                        "ina219_overflow": esp32.get("ina219_overflow"),
                        "stall_mask": esp32.get("stall_mask"),
                        "stalls_total": esp32.get("stalls_total"),
                        "crc_errors_total": st.get("crc_errors_total"),
                    }
                )
            except (OSError, urllib.error.URLError, json.JSONDecodeError) as exc:
                self.status_errors.append(str(exc))
            elapsed = time.monotonic() - t0
            wait_s = max(0.02, self.status_period_s - elapsed)
            self._stop.wait(wait_s)

    def clock_summary(self) -> dict[str, Any]:
        with self._lock:
            offsets = sorted(self._clock_offsets_ns or self._http_clock_offsets_ns)
        if not offsets:
            return {
                "moused_epoch_mono_ns": None,
                "offset_samples": 0,
                "clock_offset_spread_ms": None,
            }
        # Minimum arrival_mono_ns - moused_mono_ms*1e6 is the tightest upper bound
        # on moused's process start time in Pi CLOCK_MONOTONIC.
        min_off = offsets[0]
        p95_idx = min(len(offsets) - 1, int(0.95 * (len(offsets) - 1)))
        spread_ms = (offsets[p95_idx] - min_off) / 1_000_000.0
        return {
            "moused_epoch_mono_ns": min_off,
            "offset_samples": len(offsets),
            "clock_offset_spread_ms": round(spread_ms, 3),
        }


def capture_audio_stream(
    out_wav: Path,
    device: str,
    rate: int,
    channels: int,
    duration_s: float,
    chunk_ms: int = 20,
    discard_initial_ms: float = 150.0,
) -> dict[str, Any]:
    bytes_per_frame = channels * 2  # S16_LE
    chunk_frames = max(1, int(round(rate * chunk_ms / 1000.0)))
    chunk_bytes = chunk_frames * bytes_per_frame
    discard_frames = max(0, int(round(rate * max(0.0, discard_initial_ms) / 1000.0)))
    target_frames = int(round(rate * duration_s))

    # Over-request duration slightly in arecord and cut cleanly on exact target_frames
    # so ALSA buffer flush never truncates the tail. Request a 20 ms ALSA period
    # matching chunk_ms instead of ALSA's 125 ms default so chunks arrive smoothly
    # and audio-to-telemetry clock uncertainty stays tight.
    arecord_dur = max(1, int(duration_s + max(0.0, discard_initial_ms) / 1000.0 + 2.0))
    period_us = max(5_000, chunk_ms * 1_000)
    buffer_us = max(period_us * 8, 200_000)
    cmd = [
        "arecord",
        "-D",
        device,
        "-f",
        "S16_LE",
        "-r",
        str(rate),
        "-c",
        str(channels),
        "--period-time",
        str(period_us),
        "--buffer-time",
        str(buffer_us),
        "-t",
        "raw",
        "-d",
        str(arecord_dur),
        "-",
    ]

    stderr_lines: list[str] = []
    state_lock = threading.Lock()
    shared = {
        "frames_written": 0,
        "total_frames_read": 0,
        "xruns": 0,
        "xrun_events": [],
    }

    def drain_stderr(pipe: Any) -> None:
        for raw in pipe:
            txt = raw.decode("utf-8", errors="replace").strip()
            if not txt:
                continue
            now_ns = time.monotonic_ns()
            low = txt.lower()
            is_xrun = ("overrun" in low) or ("xrun" in low) or ("underrun" in low)
            with state_lock:
                stderr_lines.append(txt)
                if is_xrun:
                    shared["xruns"] += 1
                    shared["xrun_events"].append(
                        {
                            "frame_index": shared["frames_written"],
                            "total_frame_index": shared["total_frames_read"],
                            "arrival_mono_ns": now_ns,
                            "message": txt,
                        }
                    )

    spawn_mono_ns = time.monotonic_ns()
    spawn_unix_ns = time.time_ns()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    assert proc.stdout is not None and proc.stderr is not None
    err_thread = threading.Thread(target=drain_stderr, args=(proc.stderr,), daemon=True)
    err_thread.start()

    first_chunk_mono_ns: int | None = None
    last_chunk_mono_ns: int | None = None
    frames_discarded = 0
    frames_written = 0
    total_frames_read = 0
    # Track (kept_frame_index, total_frames_read, raw_origin_ns) across complete periods
    # from the start of the stream so unaligned discard_initial_ms introduces zero bias.
    all_chunk_records: list[tuple[int, int, int]] = []
    pre_xrun_origins_ns: list[int] = []
    gap_events: list[dict[str, Any]] = []
    prev_chunk_ns: int | None = None
    terminated_intentionally = False

    try:
        with wave.open(str(out_wav), "wb") as wf:
            wf.setnchannels(channels)
            wf.setsampwidth(2)
            wf.setframerate(rate)

            while frames_written < target_frames:
                remaining_discard = max(0, discard_frames - frames_discarded)
                remaining_keep = target_frames - frames_written
                want_frames = min(chunk_frames, remaining_discard + remaining_keep)
                want = want_frames * bytes_per_frame
                buf = bytearray()
                while len(buf) < want:
                    part = proc.stdout.read(want - len(buf))
                    if not part:
                        break
                    buf.extend(part)
                now_ns = time.monotonic_ns()
                if not buf:
                    break
                # Trim to whole sample frames if EOF occurred mid-frame.
                aligned = (len(buf) // bytes_per_frame) * bytes_per_frame
                if aligned == 0:
                    break
                chunk_n_frames = aligned // bytes_per_frame
                total_frames_read += chunk_n_frames
                raw_origin_ns = now_ns - int(round(total_frames_read * 1_000_000_000 / rate))
                all_chunk_records.append((frames_written, total_frames_read, raw_origin_ns))

                with state_lock:
                    cur_xruns = shared["xruns"]
                if cur_xruns == 0 and not gap_events:
                    pre_xrun_origins_ns.append(raw_origin_ns)

                if prev_chunk_ns is not None:
                    dt_ms = (now_ns - prev_chunk_ns) / 1_000_000.0
                    expected_ms = chunk_n_frames * 1000.0 / rate
                    if dt_ms > max(expected_ms * 3.0, expected_ms + 45.0):
                        gap_events.append(
                            {
                                "frame_index": frames_written,
                                "total_frame_index": total_frames_read - chunk_n_frames,
                                "arrival_mono_ns": now_ns,
                                "interval_ms": round(dt_ms, 2),
                                "expected_ms": round(expected_ms, 2),
                                "record_idx": len(all_chunk_records) - 1,
                            }
                        )
                prev_chunk_ns = now_ns

                skip_frames = min(chunk_n_frames, remaining_discard)
                frames_discarded += skip_frames
                keep_frames = min(chunk_n_frames - skip_frames, remaining_keep)
                if keep_frames > 0:
                    if first_chunk_mono_ns is None:
                        first_chunk_mono_ns = now_ns
                    last_chunk_mono_ns = now_ns
                    b0 = skip_frames * bytes_per_frame
                    b1 = b0 + keep_frames * bytes_per_frame
                    wf.writeframesraw(buf[b0:b1])
                    frames_written += keep_frames
                with state_lock:
                    shared["frames_written"] = frames_written
                    shared["total_frames_read"] = total_frames_read
    finally:
        if frames_written == target_frames and proc.poll() is None:
            terminated_intentionally = True
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)
        else:
            if proc.poll() is None:
                proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2.0)
        err_thread.join(timeout=1.0)

    with state_lock:
        xruns = shared["xruns"]
        xrun_events = list(shared["xrun_events"])

    # Classify each gap_event: if subsequent minimum origin permanently shifted
    # forward (or an ALSA xrun occurred), sample loss is suspected; if subsequent
    # chunks drained back onto the original origin, it was only pipe delivery delay.
    baseline_origin_ns = min(pre_xrun_origins_ns) if pre_xrun_origins_ns else (
        min(r[2] for r in all_chunk_records) if all_chunk_records else spawn_mono_ns
    )
    cleaned_gap_events: list[dict[str, Any]] = []
    for g in gap_events:
        rec_idx = g.pop("record_idx")
        after_origins = [r[2] for r in all_chunk_records[rec_idx:]]
        post_min_ns = min(after_origins) if after_origins else baseline_origin_ns
        persistent_shift_ms = round((post_min_ns - baseline_origin_ns) / 1_000_000.0, 2)
        sample_loss = (persistent_shift_ms > 25.0) or (xruns > 0)
        g["persistent_origin_shift_ms"] = persistent_shift_ms
        g["sample_loss_suspected"] = sample_loss
        cleaned_gap_events.append(g)

    # Estimate raw sample-0 from pre-discontinuity full periods, then add the exact
    # discarded sample duration so unaligned discard_initial_ms has zero clock bias.
    origin_pool = pre_xrun_origins_ns if pre_xrun_origins_ns else [r[2] for r in all_chunk_records]
    if origin_pool:
        sorted_origins = sorted(origin_pool)
        raw_start_mono_ns = sorted_origins[0]
        p95_idx = min(len(sorted_origins) - 1, int(0.95 * (len(sorted_origins) - 1)))
        chunk_jitter_ms = round((sorted_origins[p95_idx] - raw_start_mono_ns) / 1_000_000.0, 2)
        wall_drift_ms = (origin_pool[-1] - origin_pool[0]) / 1_000_000.0
        discard_dur_ns = int(round(frames_discarded * 1_000_000_000 / rate))
        audio_start_mono_ns = raw_start_mono_ns + discard_dur_ns
    else:
        audio_start_mono_ns = spawn_mono_ns
        chunk_jitter_ms = 0.0
        wall_drift_ms = None
    nominal_dur_ns = int(round(frames_written * 1_000_000_000 / rate))
    audio_end_mono_ns = audio_start_mono_ns + nominal_dur_ns

    return {
        "target_frames": target_frames,
        "frames_written": frames_written,
        "frames_discarded": frames_discarded,
        "discard_initial_ms": round(frames_discarded * 1000.0 / rate, 2),
        "duration_s": round(frames_written / rate, 4),
        "spawn_mono_ns": spawn_mono_ns,
        "spawn_unix_ns": spawn_unix_ns,
        "first_chunk_mono_ns": first_chunk_mono_ns,
        "audio_start_mono_ns": audio_start_mono_ns,
        "audio_end_mono_ns": audio_end_mono_ns,
        "last_chunk_mono_ns": last_chunk_mono_ns,
        "wall_drift_ms": round(wall_drift_ms, 2) if wall_drift_ms is not None else None,
        "chunk_jitter_ms": chunk_jitter_ms,
        "xruns": xruns,
        "xrun_events": xrun_events,
        "gap_events": cleaned_gap_events,
        "arecord_stderr": stderr_lines,
        "arecord_returncode": proc.returncode,
        "terminated_intentionally": terminated_intentionally,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Synchronized USB audio + moused telemetry recorder (#25)")
    ap.add_argument("--out", required=True, help="Output directory for manifest.json, audio.wav, telemetry.ndjson")
    ap.add_argument("--label", default="unlabeled", help="Regime label (e.g. idle, gimbal_sweep, floor_drive, bump)")
    ap.add_argument("--note", default="", help="Optional free-form note about surface or setup")
    ap.add_argument("--duration", type=float, default=5.0, help="Recording duration in seconds (default: 5.0)")
    ap.add_argument(
        "--device",
        default="hw:CARD=Camera,DEV=0",
        help="ALSA capture device (default: hw:CARD=Camera,DEV=0; also hw:CARD=Device,DEV=0)",
    )
    ap.add_argument("--rate", type=int, default=48000, help="Sample rate Hz (default: 48000)")
    ap.add_argument("--channels", type=int, default=2, help="Channel count (default: 2)")
    ap.add_argument("--gain-pct", type=int, default=None, help="Optional fixed Mic capture gain percent (0..100)")
    ap.add_argument(
        "--discard-initial-ms",
        type=float,
        default=150.0,
        help="Initial audio milliseconds to discard to drop USB mic startup DC-pop (default: 150)",
    )
    ap.add_argument("--moused-tcp", default="127.0.0.1:7420", help="moused NDJSON TCP address")
    ap.add_argument("--moused-http", default="http://127.0.0.1:7421", help="moused HTTP base URL")
    ap.add_argument("--pre-roll-s", type=float, default=0.3, help="Telemetry lead time before audio capture (s)")
    ap.add_argument("--post-roll-s", type=float, default=0.3, help="Telemetry tail time after audio capture (s)")
    ap.add_argument(
        "--overwrite",
        action="store_true",
        help="Allow replacing an existing non-empty output directory after capture succeeds",
    )
    args = ap.parse_args()

    if args.duration <= 0.0:
        print("duration must be > 0", file=sys.stderr)
        return 2
    if args.rate <= 0:
        print("rate must be > 0", file=sys.stderr)
        return 2
    if args.channels not in (1, 2):
        print("channels must be 1 or 2", file=sys.stderr)
        return 2
    if int(round(args.rate * args.duration)) < 1:
        print(
            f"duration {args.duration}s is too short: rounds to 0 audio frames at {args.rate} Hz",
            file=sys.stderr,
        )
        return 2
    if args.discard_initial_ms < 0.0:
        print("discard-initial-ms must be >= 0", file=sys.stderr)
        return 2

    # Keep audio, LiDAR payloads, and telemetry private to the local user.
    os.umask(0o077)

    out_dir = Path(args.out)
    if out_dir.exists():
        if not out_dir.is_dir():
            print(f"ERROR: output path {out_dir} exists and is not a directory", file=sys.stderr)
            return 2
        if any(out_dir.iterdir()) and not args.overwrite:
            print(
                f"ERROR: output directory {out_dir} already exists and is non-empty "
                "(pass --overwrite to replace after a validated capture)",
                file=sys.stderr,
            )
            return 2

    out_dir.parent.mkdir(parents=True, exist_ok=True)
    stage_dir = Path(
        tempfile.mkdtemp(prefix=f".{out_dir.name}.tmp-", dir=str(out_dir.parent))
    )
    os.chmod(stage_dir, 0o700)
    wav_path = stage_dir / "audio.wav"
    tel_path = stage_dir / "telemetry.ndjson"
    manifest_path = stage_dir / "manifest.json"

    try:
        card = parse_card_name(args.device)
        gain_apply = set_fixed_mic_gain(card, args.gain_pct)
        alsa_info = inspect_alsa_card(card)

        collector = TelemetryCollector(args.moused_tcp, args.moused_http, tel_path)
        collector.start()
        try:
            time.sleep(max(0.0, args.pre_roll_s))
            audio_stats = capture_audio_stream(
                out_wav=wav_path,
                device=args.device,
                rate=args.rate,
                channels=args.channels,
                duration_s=args.duration,
                discard_initial_ms=args.discard_initial_ms,
            )
            time.sleep(max(0.0, args.post_roll_s))
        finally:
            collector.stop()

        target_frames = audio_stats["target_frames"]
        frames_written = audio_stats["frames_written"]
        premature_failure = (
            not audio_stats["terminated_intentionally"]
            and audio_stats["arecord_returncode"] not in (0, None)
        )
        if frames_written < 1 or frames_written < target_frames or premature_failure:
            print(
                f"ERROR: incomplete capture from {args.device}: "
                f"got {frames_written}/{target_frames} frames "
                f"(returncode={audio_stats['arecord_returncode']}, stderr={audio_stats['arecord_stderr']})",
                file=sys.stderr,
            )
            return 1

        clock_info = collector.clock_summary()
        moused_epoch = clock_info["moused_epoch_mono_ns"]
        audio_start_moused_ms = (
            round((audio_stats["audio_start_mono_ns"] - moused_epoch) / 1_000_000.0, 3)
            if moused_epoch is not None
            else None
        )
        spread_ms = clock_info["clock_offset_spread_ms"] or 0.0
        # Conservative uncertainty combines telemetry arrival spread + audio chunk jitter + 5 ms ALSA latency margin.
        uncertainty_ms = round(spread_ms + min(audio_stats["chunk_jitter_ms"], 50.0) + 5.0, 2)

        manifest = {
            "schema": SCHEMA_VERSION,
            "label": args.label,
            "note": args.note,
            "audio_file": "audio.wav",
            "telemetry_file": "telemetry.ndjson",
            "clock": {
                "domain": "pi_clock_monotonic",
                "moused_epoch_mono_ns": moused_epoch,
                "audio_start_mono_ns": audio_stats["audio_start_mono_ns"],
                "audio_end_mono_ns": audio_stats["audio_end_mono_ns"],
                "audio_start_moused_ms": audio_start_moused_ms,
                "clock_offset_spread_ms": clock_info["clock_offset_spread_ms"],
                "clock_uncertainty_ms": uncertainty_ms if moused_epoch is not None else None,
                "offset_samples": clock_info["offset_samples"],
            },
            "audio": {
                "device": args.device,
                "card": alsa_info["card"],
                "card_description": alsa_info["description"],
                "format": "S16_LE",
                "sample_rate_hz": args.rate,
                "channels": args.channels,
                "frames": frames_written,
                "discard_initial_ms": audio_stats["discard_initial_ms"],
                "duration_s": audio_stats["duration_s"],
                "xruns": audio_stats["xruns"],
                "xrun_events": audio_stats["xrun_events"],
                "gap_events": audio_stats["gap_events"],
                "wall_drift_ms": audio_stats["wall_drift_ms"],
                "chunk_jitter_ms": audio_stats["chunk_jitter_ms"],
                "gain_applied": gain_apply,
                "mixer_controls": alsa_info["mixer_controls"],
            },
            "telemetry": {
                "tcp_connected": collector.tcp_connected,
                "events_written": collector.events_written,
                "telemetry_frames": collector.telemetry_frames,
                "status_snapshots": collector.status_snapshots,
                "tcp_errors": collector.tcp_errors[:5],
                "status_errors": collector.status_errors[:5],
            },
        }

        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

        # Publish only after full capture and manifest validation succeed.
        # Without --overwrite, use a strictly non-replacing directory rename so a
        # destination populated concurrently during capture is never overwritten.
        if not args.overwrite:
            if out_dir.exists() and (not out_dir.is_dir() or any(out_dir.iterdir())):
                print(
                    f"ERROR: output destination {out_dir} became non-empty during capture "
                    "(pass --overwrite to replace)",
                    file=sys.stderr,
                )
                return 2
            try:
                stage_dir.rename(out_dir)
            except OSError as exc:
                print(
                    f"ERROR: refusing to replace existing destination {out_dir}: {exc} "
                    "(pass --overwrite to replace)",
                    file=sys.stderr,
                )
                return 2
        else:
            backup_dir: Path | None = None
            if out_dir.exists():
                backup_dir = Path(
                    tempfile.mkdtemp(prefix=f".{out_dir.name}.old-", dir=str(out_dir.parent))
                )
                backup_dir.rmdir()
                out_dir.rename(backup_dir)
            try:
                stage_dir.rename(out_dir)
            except Exception:
                if backup_dir is not None and backup_dir.exists() and not out_dir.exists():
                    backup_dir.rename(out_dir)
                raise
            if backup_dir is not None and backup_dir.exists():
                shutil.rmtree(backup_dir, ignore_errors=True)
    finally:
        if stage_dir.exists():
            shutil.rmtree(stage_dir, ignore_errors=True)

    print(
        f"Recorded {args.label}: {audio_stats['duration_s']:.2f}s "
        f"({frames_written} frames @ {args.rate}Hz {args.channels}ch, xruns={audio_stats['xruns']}) "
        f"+ {collector.telemetry_frames} tel / {collector.status_snapshots} status "
        f"(clock_unc={manifest['clock']['clock_uncertainty_ms']}ms) -> {out_dir}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
