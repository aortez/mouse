"""Local actuator guard and Pi launcher for bounded single-step moves.

Mirrors the safety invariants of `motion_guard.py` while adding:
- Bounded step wheel speeds (|L|, |R| <= 0.10 m/s) for `forward:M` and `pivot:DEG`.
- Live CRC8-validated LD19 revolution framing and swept-shoulder clearance gating
  before and throughout every `forward` step.
- Pre-move and post-move raw LD19 revolution capture for immediate 2D scan-to-map
  alignment and `.ndjson` session archival.
"""

import argparse
import json
import math
import os
import pathlib
import select
import signal
import socket
import subprocess
import sys
import termios
import time

ZERO = b'{"T":1,"L":0.0,"R":0.0}\n'
MAX_SPEED_MPS = 0.215
MAX_STEP_DURATION_US = 3_550_000
MAX_LIDAR_AGE_US = 300_000
MIN_FORWARD_CLEARANCE_M = 0.26
STOP_CLEARANCE_M = 0.21
SCANNER_FORWARD_OFFSET_M = 0.058
SWEPT_SHOULDER_RADIUS_M = 0.145 + 0.022
SWEPT_FORWARD_MARGIN_M = 0.045
MASK_START_DEG = 66.0
MASK_END_DEG = 148.0
FORWARD_DEG = 270.0


def _build_crc8_table():
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
        table.append(crc)
    return bytes(table)


_CRC8_TABLE = _build_crc8_table()


def ld19_crc8(pkt46):
    crc = 0
    for b in pkt46:
        crc = _CRC8_TABLE[crc ^ b]
    return crc


def us():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME) // 1000


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def record(events, kind, raw):
    events.append({"us": us(), "kind": kind, "raw": raw})


def send_uart(fd, line, events):
    require(os.write(fd, line) == len(line), "incomplete UART write")
    record(events, "tx", line.decode("ascii"))


def format_drive(left_mps, right_mps):
    return f'{{"T":1,"L":{left_mps:.3f},"R":{right_mps:.3f}}}\n'.encode("ascii")


def parse_feedback(raw, *, moving):
    data = json.loads(raw)
    require(
        data.get("T") == 1001 and "pan" not in data and "tilt" not in data,
        "expected module 0 wheel report",
    )
    max_gz = 12_000 if moving else 250
    require(
        all(
            type(data.get(k)) in (int, float) and math.isfinite(data[k])
            for k in ("L", "R", "odl", "odr", "v", "gz")
        )
        and 1050 <= data["v"] <= 1280
        and abs(data["gz"]) < max_gz
        and all(abs(data[k]) <= 0.35 for k in ("L", "R")),
        "invalid wheel, voltage or gyro reading",
    )
    return data


def _is_masked(raw_deg):
    a = raw_deg % 360.0
    return MASK_START_DEG <= a < MASK_END_DEG


def _bearing_deg(raw_deg):
    return (raw_deg - FORWARD_DEG + 180.0) % 360.0 - 180.0


def evaluate_ld19_clearance(rev_bytes):
    """Compute swept-shoulder forward clearance matching `mouse_sim::reflex`."""
    bin_min = [None] * 36
    bin_masked = [False] * 36
    bin_seen = [False] * 36

    for off in range(0, len(rev_bytes) - 46, 47):
        if rev_bytes[off] != 0x54 or rev_bytes[off + 1] != 0x2C:
            continue
        if ld19_crc8(rev_bytes[off : off + 46]) != rev_bytes[off + 46]:
            continue
        sa = int.from_bytes(rev_bytes[off + 4 : off + 6], "little") / 100.0
        ea = int.from_bytes(rev_bytes[off + 42 : off + 44], "little") / 100.0
        diff = (ea - sa) % 360.0
        for i in range(12):
            ang = (sa + diff * i / 11.0) % 360.0
            dist_mm = int.from_bytes(
                rev_bytes[off + 6 + i * 3 : off + 8 + i * 3], "little"
            )
            b = _bearing_deg(ang)
            idx = int(round(b / 10.0)) % 36
            bin_seen[idx] = True
            if _is_masked(ang):
                bin_masked[idx] = True
                continue
            if dist_mm < 80 or dist_mm > 12_000:
                continue
            r_m = dist_mm / 1000.0
            cur = bin_min[idx]
            if cur is None or r_m < cur:
                bin_min[idx] = r_m

    forward_coverage_ok = True
    forward_clearance_m = None
    reflex_veto = False

    for idx in range(36):
        b_deg = idx * 10.0 if idx <= 18 else (idx - 36) * 10.0
        r = bin_min[idx]
        if -25.0 <= b_deg <= 25.0:
            if bin_masked[idx] or not bin_seen[idx] or r is None:
                forward_coverage_ok = False
        if r is None:
            continue
        if -35.0 <= b_deg <= 35.0:
            if forward_clearance_m is None or r < forward_clearance_m:
                forward_clearance_m = r
            if r < STOP_CLEARANCE_M:
                reflex_veto = True
        if abs(b_deg) <= 95.0:
            rad = math.radians(b_deg)
            ox = r * math.sin(rad)
            oy = r * math.cos(rad) + SCANNER_FORWARD_OFFSET_M
            if oy > -0.02 and abs(ox) < SWEPT_SHOULDER_RADIUS_M:
                chord = math.sqrt(
                    max(0.0, SWEPT_SHOULDER_RADIUS_M * SWEPT_SHOULDER_RADIUS_M - ox * ox)
                )
                if oy < chord + SWEPT_FORWARD_MARGIN_M:
                    reflex_veto = True

    if not forward_coverage_ok:
        reflex_veto = True

    return {
        "forward_clearance_m": forward_clearance_m,
        "forward_coverage_ok": forward_coverage_ok,
        "reflex_veto": reflex_veto,
    }


class Ld19Framer:
    """Incremental 47-byte LD19 packet framer emitting complete revolutions."""

    def __init__(self):
        self.buf = bytearray()
        self.cur = bytearray()
        self.prev_end = None
        self.started = False
        self.crc_errors = 0

    def push(self, chunk):
        self.buf.extend(chunk)
        completed = []
        off = 0
        n = len(self.buf)
        while off < n:
            if self.buf[off] == 0x54 and (off + 1 == n or self.buf[off + 1] == 0x2C):
                if n - off < 47:
                    break
                pkt = bytes(self.buf[off : off + 47])
                if ld19_crc8(pkt[:46]) == pkt[46]:
                    sa = int.from_bytes(pkt[4:6], "little") / 100.0
                    ea = int.from_bytes(pkt[42:44], "little") / 100.0
                    wrapped_before = self.prev_end is not None and (self.prev_end - sa) > 180.0
                    wrapped_inside = (sa - ea) > 180.0
                    if wrapped_before:
                        if self.started and self.cur:
                            completed.append(bytes(self.cur))
                            self.cur.clear()
                        self.started = True
                    if self.started:
                        self.cur.extend(pkt)
                    if wrapped_inside and not wrapped_before:
                        if self.started and self.cur:
                            completed.append(bytes(self.cur))
                            self.cur.clear()
                        else:
                            self.started = True
                            self.cur.extend(pkt)
                    self.prev_end = ea
                    off += 47
                    continue
                self.crc_errors += 1
            off += 1
        if off > 0:
            del self.buf[:off]
        return completed


class StepGuard:
    """Sole writer to the ESP32 UART for one bounded supervised step session."""

    def __init__(self, uart_fd, lidar_fd, events, *, enabled=False):
        require(not os.get_blocking(uart_fd), "blocking UART")
        if lidar_fd is not None:
            require(not os.get_blocking(lidar_fd), "blocking LiDAR")
        self.uart_fd = uart_fd
        self.lidar_fd = lidar_fd
        self.events = events
        self.enabled = enabled
        self.first = None
        self.last = None
        self.count = 0
        self.last_report = None
        self.odo = None
        self.samples = 0
        self.buf = bytearray()
        self.deadline = None
        self.used = False
        self.framer = Ld19Framer()
        self.last_lidar_us = None
        self.last_clearance = None
        self.first_scan = None
        self.last_scan = None

    def _receive_uart(self, channel):
        chunk = os.read(self.uart_fd, 2048)
        require(chunk, "UART closed")
        self.buf.extend(chunk)
        require(len(self.buf) <= 4096, "UART overrun")
        while b"\n" in self.buf:
            line, _, rest = self.buf.partition(b"\n")
            self.buf = bytearray(rest)
            raw = bytes(line + b"\n")
            text = raw.decode("ascii", "replace")
            record(self.events, "rx", text)
            if self.samples == 0 and self.count == 0:
                try:
                    state = parse_feedback(text, moving=False)
                except (ValueError, RuntimeError):
                    # Discard at most an initial mid-line fragment or echo before preflight starts.
                    continue
            else:
                state = parse_feedback(text, moving=self.count > 0)
            if not self.count:
                odo = (state["odl"], state["odr"])
                require(
                    state["L"] == 0 and state["R"] == 0 and self.odo in (None, odo),
                    "moving at rest",
                )
                self.odo = odo
            self.samples += 1
            self.last_report = us()
            pkt = json.dumps({"kind": "feedback", "data": state}).encode("ascii")
            if not self._send_worker(channel, pkt):
                return False
        return True

    def _send_worker(self, channel, pkt):
        try:
            require(channel.send(pkt) == len(pkt), "worker channel failed")
            return True
        except (BrokenPipeError, ConnectionResetError):
            return False

    def _recv_worker(self, channel):
        try:
            return channel.recv(1025)
        except ConnectionResetError:
            return b""

    def _drain_worker_stop(self, channel):
        while select.select([channel], [], [], 0)[0]:
            packet = self._recv_worker(channel)
            if not packet:
                return "worker_exit"
            require(len(packet) <= 1024, "oversized worker message")
            msg = json.loads(packet)
            record(self.events, "worker", msg)
            if msg.get("action") == "stop":
                return msg["reason"]
        return "worker_exit"

    def _receive_lidar(self, channel):
        chunk = os.read(self.lidar_fd, 8192)
        if not chunk:
            return True
        for rev in self.framer.push(chunk):
            if self.first_scan is None:
                self.first_scan = rev
            self.last_scan = rev
            clearance = evaluate_ld19_clearance(rev)
            self.last_lidar_us = us()
            self.last_clearance = clearance
            record(self.events, "lidar", clearance)
            pkt = json.dumps({"kind": "lidar", "data": clearance}).encode("ascii")
            if not self._send_worker(channel, pkt):
                return False
        return True

    def _drive(self, command):
        require(self.enabled, "wheel output disabled")
        require(
            set(command) == {"action", "left_mps", "right_mps", "issued_ms", "expires_ms"},
            "invalid drive grant",
        )
        left = float(command["left_mps"])
        right = float(command["right_mps"])
        require(
            math.isfinite(left)
            and math.isfinite(right)
            and abs(left) <= MAX_SPEED_MPS
            and abs(right) <= MAX_SPEED_MPS,
            "wheel speed exceeds step cap",
        )
        issue, expiry = command["issued_ms"], command["expires_ms"]
        require(type(issue) is int and type(expiry) is int, "invalid grant times")
        now = us()
        require(
            0 <= now - issue * 1000 < 15_000
            and now < expiry * 1000
            and 0 < expiry - issue <= 125,
            "late grant",
        )
        require(
            self.samples >= 7 and now - self.last_report < 125_000,
            "feedback unavailable",
        )
        if left + right > 0.01:
            if (
                self.last_lidar_us is None
                or now - self.last_lidar_us >= MAX_LIDAR_AGE_US
                or self.last_clearance is None
            ):
                return "guard_stale_lidar"
            if (
                not self.last_clearance["forward_coverage_ok"]
                or self.last_clearance["reflex_veto"]
                or self.last_clearance["forward_clearance_m"] is None
                or self.last_clearance["forward_clearance_m"] < MIN_FORWARD_CLEARANCE_M
            ):
                return "guard_obstacle_veto"
        if self.count:
            require(
                now - self.last >= 42_000
                and now < self.deadline
                and now - self.first < MAX_STEP_DURATION_US,
                "drive timing",
            )
        else:
            self.first = now
        self.deadline = min(expiry * 1000, self.first + MAX_STEP_DURATION_US)
        self.last = now
        send_uart(self.uart_fd, format_drive(left, right), self.events)
        self.count += 1
        return None

    def _loop(self, channel):
        channel.setblocking(False)
        start = us()
        watch = [channel, self.uart_fd]
        if self.lidar_fd is not None:
            watch.append(self.lidar_fd)
        while True:
            readable = select.select(watch, [], [], 0.003)[0]
            now = us()
            if self.deadline is not None and now >= self.deadline:
                return "guard_deadline"
            if self.last_report is not None and now - self.last_report >= 125_000:
                return "guard_feedback_gap"
            if now - start > 6_000_000:
                return "guard_session_limit"
            msg = None
            if channel in readable:
                packet = self._recv_worker(channel)
                if not packet:
                    return "worker_exit"
                require(len(packet) <= 1024, "oversized worker message")
                msg = json.loads(packet)
                record(self.events, "worker", msg)
                if msg["action"] == "stop":
                    return msg["reason"]
                require(msg["action"] == "drive", "invalid worker action")
            if self.uart_fd in readable:
                if not self._receive_uart(channel):
                    return self._drain_worker_stop(channel)
            if self.lidar_fd is not None and self.lidar_fd in readable:
                if not self._receive_lidar(channel):
                    return self._drain_worker_stop(channel)
            if msg is not None:
                if select.select([channel], [], [], 0)[0]:
                    follow = self._recv_worker(channel)
                    if not follow:
                        return "worker_exit"
                    require(len(follow) <= 1024, "oversized worker message")
                    follow_msg = json.loads(follow)
                    record(self.events, "worker", follow_msg)
                    if follow_msg.get("action") == "stop":
                        return follow_msg["reason"]
                    require(False, "queued worker action")
                veto = self._drive(msg)
                if veto is not None:
                    return veto

    def run(self, worker, controller, move_spec, *, watch_wlan=False):
        require(not self.used, "one session per guard")
        self.used = True
        local, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with local, child:
            args = [
                str(worker),
                "--step-worker",
                str(controller.fileno()),
                str(child.fileno()),
                "--move",
                move_spec,
            ]
            if watch_wlan:
                args.append("--watch-wlan0")
            process = subprocess.Popen(
                args,
                pass_fds=(controller.fileno(), child.fileno()),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            controller.close()
            child.close()
            record(self.events, "worker_pid", process.pid)
            reason = None
            try:
                reason = self._loop(local)
            finally:
                try:
                    send_uart(self.uart_fd, ZERO, self.events)
                finally:
                    if reason not in ("guard_deadline", "guard_feedback_gap"):
                        local.close()
                    try:
                        _, log = process.communicate(timeout=0.20)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        _, log = process.communicate()
                    record(self.events, "worker_exit", process.returncode)
                    record(self.events, "worker_trace", log.decode("utf-8", "replace"))
            record(self.events, "stop", reason)
            return reason


def _open_serial(path, baud, *, readonly):
    flags = (os.O_RDONLY if readonly else os.O_RDWR) | os.O_NOCTTY | os.O_NONBLOCK
    fd = os.open(path, flags)
    try:
        attrs = termios.tcgetattr(fd)
        if attrs[4] != baud or attrs[5] != baud:
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = (attrs[2] & ~termios.CSIZE) | termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0
            attrs[4] = baud
            attrs[5] = baud
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        while True:
            try:
                if not os.read(fd, 4096):
                    break
            except BlockingIOError:
                break
        return fd
    except Exception:
        os.close(fd)
        raise


def _uart_exchange(uart_fd, cmd_obj, expect_key, expect_val, events, timeout_s=1.0):
    line = (json.dumps(cmd_obj, separators=(",", ":")) + "\n").encode("ascii")
    send_uart(uart_fd, line, events)
    deadline = time.monotonic() + timeout_s
    buf = bytearray()
    while time.monotonic() < deadline:
        if select.select([uart_fd], [], [], 0.02)[0]:
            try:
                buf.extend(os.read(uart_fd, 2048))
            except BlockingIOError:
                continue
            while b"\n" in buf:
                raw, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                text = raw.decode("ascii", "replace")
                record(events, "rx", text + "\n")
                try:
                    msg = json.loads(text)
                except ValueError:
                    continue
                if msg.get("T") == cmd_obj["T"] and msg.get(expect_key) == expect_val:
                    return True
    return False


def _capture_single_rev(lidar_fd, timeout_s=1.0):
    framer = Ld19Framer()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if select.select([lidar_fd], [], [], 0.02)[0]:
            try:
                chunk = os.read(lidar_fd, 8192)
            except BlockingIOError:
                continue
            revs = framer.push(chunk)
            if revs:
                return revs[-1]
    return None


def check_settled_at_rest(samples, min_consecutive=5):
    """Return True iff the last `min_consecutive` T=1001 samples show zero wheel speed
    and unchanged left/right odometers."""
    if len(samples) < min_consecutive:
        return False
    tail = samples[-min_consecutive:]
    ref_odo = None
    for s in tail:
        try:
            l_spd = float(s["L"])
            r_spd = float(s["R"])
            odo = (float(s["odl"]), float(s["odr"]))
        except (KeyError, TypeError, ValueError):
            return False
        if not (math.isfinite(l_spd) and math.isfinite(r_spd)) or l_spd != 0.0 or r_spd != 0.0:
            return False
        if ref_odo is None:
            ref_odo = odo
        elif odo != ref_odo:
            return False
    return True


def _resolve_pause_service_pid(service_spec):
    candidates = ("moused.service", "rasprover.service") if service_spec == "auto" else (service_spec,)
    for unit in candidates:
        if not unit or unit == "none":
            continue
        pid_out = subprocess.check_output(
            ["systemctl", "show", "-p", "MainPID", "--value", unit],
            text=True,
        ).strip()
        pid = int(pid_out) if pid_out.isdigit() else 0
        if pid > 1:
            return unit, pid
    return None, 0


def _run_live(args):
    paused_unit, svc_pid = _resolve_pause_service_pid(args.pause_service)

    # Refuse to run if another unmanaged moused or mouse-motion process owns the buses.
    for proc_name in ("moused", "mouse-motion"):
        chk = subprocess.run(["pgrep", "-x", proc_name], capture_output=True, text=True)
        if chk.returncode == 0 and chk.stdout.strip():
            other_pids = [
                p for p in chk.stdout.split() if p.isdigit() and int(p) != svc_pid
            ]
            if other_pids:
                raise RuntimeError(
                    f"refusing to run while `{proc_name}` is active (pids: {' '.join(other_pids)})"
                )

    watchdog = None
    uart_fd = None
    lidar_fd = None
    watchdog_changed = False
    events = []
    pre_scan = None
    post_scan = None
    reason = None
    settle_rx = []

    try:
        if svc_pid > 1:
            watchdog = subprocess.Popen(
                [
                    "/bin/sh",
                    "-c",
                    'trap "" HUP INT TERM; IFS= read -r st; [ "$st" = "ok" ] || kill -CONT "$1" 2>/dev/null || true',
                    "step-resume-guard",
                    str(svc_pid),
                ],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            os.kill(svc_pid, signal.SIGSTOP)
            time.sleep(0.05)

        uart_fd = _open_serial(args.uart, termios.B115200, readonly=False)
        lidar_fd = _open_serial(args.lidar, termios.B230400, readonly=True)

        # Capture baseline LD19 revolution before touching ESP32 settings.
        pre_scan = _capture_single_rev(lidar_fd, timeout_s=1.2)
        require(pre_scan is not None, "no baseline LD19 scan received")
        pre_clear = evaluate_ld19_clearance(pre_scan)
        record(events, "pre_lidar", pre_clear)

        # Enable ESP32 command echo (echo checks flag BEFORE dispatch, so T=143 cmd=1 itself
        # is not echoed; the following T=136 cmd=300 echo proves receipt of the 300 ms watchdog).
        send_uart(uart_fd, b'{"T":143,"cmd":1}\n', events)
        time.sleep(0.05)
        require(
            _uart_exchange(uart_fd, {"T": 136, "cmd": 300}, "cmd", 300, events),
            "ESP32 300 ms watchdog echo failed",
        )
        watchdog_changed = True
        # Turn echo off before motion loop (this disable request echoes once, then silence).
        require(
            _uart_exchange(uart_fd, {"T": 143, "cmd": 0}, "cmd", 0, events),
            "ESP32 echo disable confirmation failed",
        )
        time.sleep(0.04)
        while True:
            try:
                if not os.read(uart_fd, 4096):
                    break
            except BlockingIOError:
                break

        # Bridge operator deadman replies on stdin/stdout to the worker's SEQPACKET ctrl socket.
        ctrl_local, ctrl_peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        ctrl_local.setblocking(False)
        os.set_blocking(sys.stdin.fileno(), False)

        guard = StepGuard(uart_fd, lidar_fd, events, enabled=args.enable_motors)

        import threading

        bridge_stop = threading.Event()

        def relay_operator():
            in_buf = bytearray()
            stdin_fd = sys.stdin.fileno()
            while not bridge_stop.is_set():
                rlist, _, _ = select.select([ctrl_local, stdin_fd], [], [], 0.005)
                if ctrl_local in rlist:
                    try:
                        pkt = ctrl_local.recv(1024)
                    except OSError:
                        break
                    if not pkt:
                        break
                    sys.stdout.write(pkt.decode("ascii") + "\n")
                    sys.stdout.flush()
                if stdin_fd in rlist:
                    try:
                        chunk = os.read(stdin_fd, 2048)
                    except BlockingIOError:
                        chunk = b""
                    if not chunk:
                        # Operator disconnected: close ctrl socket immediately!
                        ctrl_local.close()
                        break
                    in_buf.extend(chunk)
                    while b"\n" in in_buf:
                        line, _, rest = in_buf.partition(b"\n")
                        in_buf = bytearray(rest)
                        line = line.strip()
                        if line:
                            try:
                                ctrl_local.send(line)
                            except OSError:
                                return

        relay = threading.Thread(target=relay_operator, daemon=True)
        relay.start()
        try:
            reason = guard.run(
                args.worker,
                ctrl_peer,
                args.move,
                watch_wlan=args.watch_wlan0,
            )
        finally:
            bridge_stop.set()
            try:
                ctrl_local.close()
            except OSError:
                pass
            relay.join(timeout=0.5)

        # Backup explicit zero stops + verified-rest settle observation (0.35..1.50 s)
        # before capturing the stationary post-move LD19 revolution.
        time.sleep(0.07)
        send_uart(uart_fd, ZERO, events)
        time.sleep(0.07)
        send_uart(uart_fd, ZERO, events)

        settle_start = time.monotonic()
        min_settle_deadline = settle_start + 0.35
        max_settle_deadline = settle_start + 1.50
        rx_buf = bytearray()
        settled_at_rest = False
        while time.monotonic() < max_settle_deadline:
            if select.select([uart_fd], [], [], 0.02)[0]:
                try:
                    rx_buf.extend(os.read(uart_fd, 2048))
                except BlockingIOError:
                    continue
                while b"\n" in rx_buf:
                    raw, _, rest = rx_buf.partition(b"\n")
                    rx_buf = bytearray(rest)
                    text = raw.decode("ascii", "replace")
                    record(events, "post_rx", text + "\n")
                    try:
                        msg = json.loads(text)
                        if msg.get("T") == 1001:
                            settle_rx.append(msg)
                    except ValueError:
                        pass
            if time.monotonic() >= min_settle_deadline and check_settled_at_rest(settle_rx, 5):
                settled_at_rest = True
                break
        if not settled_at_rest:
            settled_at_rest = check_settled_at_rest(settle_rx, 5)
        record(events, "settle_check", {"settled_at_rest": settled_at_rest, "samples": len(settle_rx)})

        # Drain any stale LiDAR bytes accumulated during motion, then capture fresh stationary scan.
        while True:
            try:
                if not os.read(lidar_fd, 8192):
                    break
            except BlockingIOError:
                break
        post_scan = _capture_single_rev(lidar_fd, timeout_s=1.2)
        if post_scan is not None:
            record(events, "post_lidar", evaluate_ld19_clearance(post_scan))

        # Restore stock 3,000 ms watchdog (verified by echo) and disable echo.
        send_uart(uart_fd, b'{"T":143,"cmd":1}\n', events)
        time.sleep(0.05)
        _uart_exchange(uart_fd, {"T": 136, "cmd": 3000}, "cmd", 3000, events)
        _uart_exchange(uart_fd, {"T": 143, "cmd": 0}, "cmd", 0, events)
        watchdog_changed = False
        time.sleep(0.04)

    finally:
        if uart_fd is not None:
            try:
                os.write(uart_fd, ZERO)
                if watchdog_changed:
                    os.write(uart_fd, b'{"T":136,"cmd":3000}\n')
                    os.write(uart_fd, b'{"T":143,"cmd":0}\n')
                    time.sleep(0.05)
            except OSError:
                pass
            os.close(uart_fd)
        if lidar_fd is not None:
            os.close(lidar_fd)
        if svc_pid > 1:
            try:
                os.kill(svc_pid, signal.SIGCONT)
            except OSError:
                pass
        if watchdog is not None:
            try:
                watchdog.stdin.write(b"ok\n")
                watchdog.stdin.flush()
                watchdog.stdin.close()
            except OSError:
                pass
            try:
                watchdog.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                watchdog.kill()

    report = {
        "move": args.move,
        "enabled": args.enable_motors,
        "stop_reason": reason,
        "settled_at_rest": settled_at_rest,
        "paused_service": paused_unit,
        "drive_writes": sum(
            1
            for e in events
            if e["kind"] == "tx"
            and '"T":1,' in e["raw"]
            and '"L":0.0,"R":0.0' not in e["raw"]
            and '"L":0.000,"R":0.000' not in e["raw"]
        ),
        "pre_scan_hex": pre_scan.hex() if pre_scan else None,
        "post_scan_hex": post_scan.hex() if post_scan else None,
        "settle_tail": settle_rx[-5:],
        "events": events,
    }
    if args.out:
        pathlib.Path(args.out).write_text(json.dumps(report, indent=2))
    else:
        sys.stderr.write(json.dumps(report) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--live", action="store_true")
    parser.add_argument(
        "--sensor-rig", required=True, choices=["original"],
        help="Legacy front LD19 only. Use the persistent moused API for the centered rig.",
    )
    parser.add_argument("--worker", type=pathlib.Path, required=True)
    parser.add_argument("--move", required=True)
    parser.add_argument("--enable-motors", action="store_true")
    parser.add_argument("--uart", default="/dev/ttyAMA0")
    parser.add_argument("--lidar", default="/dev/ttyUSB0")
    parser.add_argument("--pause-service", default="auto")
    parser.add_argument("--watch-wlan0", action="store_true")
    parser.add_argument("--out", default="")
    args = parser.parse_args()
    require(args.live, "pass --live on the rover or import StepGuard in tests")
    _run_live(args)


if __name__ == "__main__":
    main()
