"""Local actuator guard for one wheels-clear session.

The trusted launcher owns a nonblocking serial descriptor, preflights the stand
and controller, sets the ESP32 watchdog, and restores stock operation. Nothing
here opens a device, accepts a connection, starts a service or turns a recording
into a wheel command. The worker never inherits the serial descriptor.
"""

import json
import math
import os
import select
import socket
import subprocess
import time

ZERO = b'{"T":1,"L":0.0,"R":0.0}\n'
FORWARD = b'{"T":1,"L":0.08,"R":0.08}\n'


def us():
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME) // 1000


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def record(events, kind, raw):
    events.append({"us": us(), "kind": kind, "raw": raw})


def send_uart(fd, line, events):
    require(os.write(fd, line) == len(line), "incomplete UART write")
    record(events, "tx", line.decode())


def feedback(raw):
    data = json.loads(raw)
    require(
        data.get("T") == 1001 and "pan" not in data and "tilt" not in data,
        "expected module 0 wheel report",
    )
    require(
        all(
            type(data.get(k)) in (int, float) and math.isfinite(data[k])
            for k in ("L", "R", "odl", "odr", "v", "gz")
        )
        and 1100 <= data["v"] <= 1280
        and abs(data["gz"]) < 180
        and all(-0.02 <= data[k] < 0.2 for k in ("L", "R")),
        "invalid wheel, voltage or gyro reading",
    )
    return data


class Guard:
    """Only this process writes to the UART. Timing uses the same Pi clock as Rust."""

    def __init__(self, fd, events, *, enabled=False, notify_fd=None):
        require(not os.get_blocking(fd), "blocking UART")
        if notify_fd is not None:
            require(not os.get_blocking(notify_fd), "blocking event pipe")
        self.fd = fd
        self.events = events
        self.enabled = enabled
        self.notify_fd = notify_fd
        self.first = None
        self.last = None
        self.count = 0
        self.last_report = None
        self.odo = None
        self.samples = 0
        self.buf = bytearray()
        self.deadline = None
        self.used = False

    def _receive_uart(self, channel):
        chunk = os.read(self.fd, 1024)
        require(chunk, "UART closed")
        self.buf.extend(chunk)
        require(len(self.buf) <= 1024, "UART overrun")
        if b"\n" not in self.buf:
            return
        line, _, rest = self.buf.partition(b"\n")
        self.buf = rest
        require(b"\n" not in rest, "buffered feedback")
        raw = line + b"\n"
        record(self.events, "rx", raw.decode("ascii"))
        state = feedback(raw)
        if not self.count:
            odo = (state["odl"], state["odr"])
            require(
                state["L"] == state["R"] == 0 and self.odo in (None, odo),
                "moving at rest",
            )
            self.odo = odo
        self.samples += 1
        self.last_report = us()
        try:
            require(channel.send(raw) == len(raw), "feedback channel failed")
        except (BrokenPipeError, ConnectionResetError):
            return False
        return True

    def _forward(self, command):
        require(self.enabled, "wheel output disabled")
        require(set(command) == {"action", "issued_ms", "expires_ms"}, "invalid grant")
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
        require(self.count < 7, "write limit")
        if self.count:
            require(
                now - self.last >= 45_000
                and now < self.deadline
                and now - self.first < 350_000,
                "drive timing",
            )
        else:
            self.first = now
        self.deadline = min(expiry * 1000, self.first + 350_000)
        self.last = now
        send_uart(self.fd, FORWARD, self.events)
        self.count += 1
        if self.notify_fd is not None:
            require(os.write(self.notify_fd, b"+") == 1, "event pipe failed")

    def _loop(self, channel):
        channel.setblocking(False)
        start = us()
        while True:
            readable = select.select([channel, self.fd], [], [], 0.003)[0]
            now = us()
            if self.deadline is not None and now >= self.deadline:
                return "guard_deadline"
            if self.last_report is not None and now - self.last_report >= 125_000:
                return "guard_feedback_gap"
            if now - start > 2_000_000:
                return "guard_session_limit"
            msg = None
            if channel in readable:
                try:
                    packet = channel.recv(513)
                except ConnectionResetError:
                    return "worker_exit"
                if not packet:
                    return "worker_exit"
                require(len(packet) <= 512, "oversized worker message")
                msg = json.loads(packet)
                record(self.events, "worker", msg)
                if msg["action"] == "stop":
                    return msg["reason"]
                require(msg["action"] == "forward", "invalid worker action")
            if self.fd in readable:
                if self._receive_uart(channel) is False:
                    while select.select([channel], [], [], 0)[0]:
                        try:
                            packet = channel.recv(513)
                        except ConnectionResetError:
                            return "worker_exit"
                        if not packet:
                            return "worker_exit"
                        require(len(packet) <= 512, "oversized worker message")
                        end_msg = json.loads(packet)
                        record(self.events, "worker", end_msg)
                        if end_msg["action"] == "stop":
                            return end_msg["reason"]
                    return "worker_exit"
            if msg is not None:
                require(
                    not select.select([channel], [], [], 0)[0], "queued worker action"
                )
                self._forward(msg)

    def run(self, worker, controller, *, watch_wlan=False):
        require(not self.used, "one session per guard")
        self.used = True
        local, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with local, child:
            args = [
                str(worker),
                "--worker",
                str(controller.fileno()),
                str(child.fileno()),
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
                # Stop before waiting on any process, log output or connection.
                try:
                    send_uart(self.fd, ZERO, self.events)
                finally:
                    # A local deadline can win the race with the identical
                    # worker deadline. Let the worker report its decision
                    # after zero. No further grants are read or executed.
                    if reason not in ("guard_deadline", "guard_feedback_gap"):
                        local.close()
                    if self.notify_fd is not None:
                        try:
                            os.write(self.notify_fd, b"-")
                        except OSError:
                            pass
                    try:
                        _, log = process.communicate(timeout=0.15)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        _, log = process.communicate()
                    record(self.events, "worker_exit", process.returncode)
                    record(self.events, "worker_trace", log.decode("utf-8", "replace"))
            record(self.events, "stop", reason)
            return reason
