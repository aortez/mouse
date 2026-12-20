"""Parked ROS Driver experiment for a RaspRover with stock gimbal and echo off.

Run on the Pi only. Temporarily selects module 0 and enables UART echo.
The only writes are T=4 (module) and T=143 (echo). See docs/gimbal-timing.md.
"""

import json
import math
import os
import random
import select
import signal
import subprocess
import sys
import termios
import time

now = time.monotonic


def check(ok, why):
    if not ok:
        raise RuntimeError(why)


def output(*args):
    return subprocess.check_output(args, text=True, timeout=3).strip()


def idle():
    return not output("ss", "-Htn", "state", "established", "( sport = :5000 )")


def require_parked(v):
    global encoders
    check(
        all(
            type(v.get(k)) in (int, float) and math.isfinite(v[k])
            for k in ("L", "R", "odl", "odr", "gz", "v")
        ),
        "missing field",
    )
    odo = (v["odl"], v["odr"])
    if encoders is None:
        encoders = odo
    check(odo == encoders and v["L"] == v["R"] == 0, "wheel feedback changed")


def note(kind, raw):
    records.append(
        {"us": (time.monotonic_ns() - start) // 1000, "kind": kind, "raw": raw}
    )


def echo(enabled, probe):
    # Reapply the same setting. Positive IDs match responses without issuing
    # any actuator commands. Negative IDs are setup or teardown.
    cmd = (
        json.dumps(
            {"T": 143, "cmd": int(enabled), "probe": probe}, separators=(",", ":")
        )
        + "\n"
    ).encode()
    check(os.write(fd, cmd) == len(cmd), "short echo write")
    note("tx", cmd.decode())


def capture(name, secs, expected, settle, probes=0):
    rnd = random.Random(42)  # identical nonuniform schedule in each phase
    next_probe = settle + 0.1
    sent = 0
    note("phase", name)
    begin = now()
    n = 0
    returned = set()
    while now() < begin + secs:
        if sent < probes and now() >= begin + next_probe:
            echo(True, 100 * probes_by_phase[name] + sent)
            sent += 1
            next_probe += rnd.uniform(0.34, 0.45)
        wake = begin + (next_probe if sent < probes else secs)
        if not select.select([fd], [], [], max(0, wake - now()))[0]:
            continue
        b = os.read(fd, 4096)
        check(bool(b), "UART closed")
        buf.extend(b)
        while b"\n" in buf:
            line, _, end = buf.partition(b"\n")
            buf[:] = end
            line = line.decode("ascii", "replace") + "\n"
            note("rx", line)
            try:
                v = json.loads(line)
            except ValueError:
                continue
            if not isinstance(v, dict):
                continue
            if v.get("T") == 143:
                probe = v.get("probe")
                check(probe != -3, "echo still enabled")
                if (
                    probes
                    and type(probe) is int
                    and probe // 100 == probes_by_phase[name]
                ):
                    returned.add(probe)
            if v.get("T") != 1001:
                continue
            require_parked(v)
            if now() - begin < settle:
                continue
            check(
                ("pan" in v) == expected and ("tilt" in v) == expected,
                "module mismatch " + name,
            )
            n += 1
    check(n >= 5 and sent == probes, "insufficient telemetry " + name)
    return len(returned)


def module(which):
    cmd = {0: b'{"T":4,"cmd":0}\n', 2: b'{"T":4,"cmd":2}\n'}[which]
    check(os.write(fd, cmd) == len(cmd), "short UART write")
    note("tx", cmd.decode())


def interrupted(*_):
    raise InterruptedError


probes_by_phase = {"original": 1, "without_gimbal": 2, "restored": 3}


def restore():
    # Restore the module while echo is still on. Its last echoed command
    # should be the disable request, never the following verification probe.
    module(2)
    echo(False, -2)
    capture("reset", 1.8, True, 0.45)
    echo(False, -3)
    capture("verified", 1.8, True, 0.25)


def check_http():
    output(
        "curl", "-fsS", "--max-time", "2", "-o", "/dev/null", "http://127.0.0.1:5000/"
    )


def run():
    global fd, encoders, buf, records, start
    if sys.argv[1:] != ["--parked"]:
        sys.exit(
            "Requires --parked. This pauses stock controls and temporarily changes gimbal polling."
        )
    dev = "/dev/ttyAMA0"
    check_http()
    pid = int(
        output("systemctl", "show", "rasprover.service", "-p", "MainPID", "--value")
    )
    check(
        pid > 1 and output("ps", "-o", "state=", "-p", str(pid)) in ("S", "R"),
        "stock app not running",
    )
    check(
        output("fuser", dev) == str(pid) and idle(),
        "UART busy or browser controls active",
    )
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attr = termios.tcgetattr(fd)
    check(
        attr[4:6] == [termios.B115200] * 2 and not attr[3] & termios.ICANON,
        "unexpected UART",
    )
    encoders = None
    buf = bytearray()
    records = []
    start = time.monotonic_ns()
    guard = None
    for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP, signal.SIGALRM):
        signal.signal(sig, interrupted)
    signal.alarm(53)
    try:
        os.kill(pid, signal.SIGSTOP)
        time.sleep(0.05)
        check(
            output("ps", "-o", "state=", "-p", str(pid)) == "T", "could not pause app"
        )
        termios.tcflush(fd, termios.TCIFLUSH)
        capture("preflight", 2, True, 0.3)
        check(idle(), "control session opened")
        # A separate process restores the two settings if the parent dies.
        rd, wr = os.pipe()
        guard = os.fork()
        if guard == 0:
            for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
                signal.signal(sig, signal.SIG_IGN)
            os.close(wr)
            try:
                if not select.select([rd], [], [], 48)[0] or os.read(rd, 1) != b"o":
                    try:
                        module(2)
                        echo(False, -4)
                    finally:
                        os.kill(pid, signal.SIGCONT)
            finally:
                os._exit(0)
        os.close(rd)
        try:
            echo(True, -1)
            check(capture("original", 12, True, 1.5, 24) >= 20, "missing echo stream")
            module(0)
            capture("without_gimbal", 12, False, 1.5, 24)
            module(2)
            capture("restored", 12, True, 1.5, 24)
        finally:
            restore()
            os.write(wr, b"o")
    finally:
        signal.alarm(0)
        try:
            if guard:
                os.close(wr)
                os.waitpid(guard, 0)
        finally:
            os.close(fd)
            os.kill(pid, signal.SIGCONT)
        try:
            check_http()
            check(
                output(
                    "systemctl", "show", "rasprover.service", "-p", "MainPID", "--value"
                )
                == str(pid),
                "service restarted",
            )
            note("end", "app resumed")
        finally:
            for r in records:
                print(json.dumps(r))


if __name__ == "__main__":
    run()
