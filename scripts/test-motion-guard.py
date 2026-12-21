"""Linux integration tests. Uses a pseudo-terminal and local sockets only."""

import argparse
import concurrent.futures
import itertools
import json
import os
import pathlib
import pty
import select
import signal
import socket
import tty

from motion_guard import FORWARD, ZERO, Guard, require, us


def exercise(worker, case, old=None):
    master, uart = pty.openpty()
    tty.setraw(uart)
    os.set_blocking(uart, False)
    ctrl, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    events = []
    physical = []
    guard = Guard(uart, events, enabled=case != "disabled")
    output = None
    holds = 0
    start = due = us()
    active = True
    acted = False
    prev = old
    next_odo = 0
    data = bytearray()
    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(guard.run, worker, peer)
            while not pending.done() or select.select([master], [], [], 0)[0]:
                now = us()
                require(now - start < 3_000_000, "hang")
                if now >= due:
                    due = now + 50_000
                    moving = bool(physical) and physical[-1][1] == FORWARD
                    speed = 0.07 if moving else 0.0
                    if moving:
                        next_odo += 1
                    msg = {
                        "T": 1001,
                        "L": speed,
                        "R": speed,
                        "odl": next_odo,
                        "odr": next_odo,
                        "v": 1220,
                        "ax": 0 if case == "frozen" else (now // 1000) % 1000,
                        "ay": -22,
                        "az": 8700,
                        "gx": -1,
                        "gy": 5,
                        "gz": -12,
                        "mx": -300,
                        "my": 120,
                        "mz": 1100,
                    }
                    if case == "missing-axis":
                        del msg["ax"]
                    if not (case == "lost-feedback" and moving):
                        os.write(master, (json.dumps(msg) + "\r\n").encode())
                ready = select.select(
                    [master, ctrl] if active else [master], [], [], 0.003
                )[0]
                if master in ready:
                    data.extend(os.read(master, 4096))
                    while b"\n" in data:
                        line, _, data = data.partition(b"\n")
                        packet = bytes(line + b"\n")
                        require(packet in (FORWARD, ZERO), "unexpected motor output")
                        physical.append((us(), packet))
                        if packet == FORWARD and not acted:
                            acted = True
                            pid = next(
                                e["raw"] for e in events if e["kind"] == "worker_pid"
                            )
                            if case == "worker-kill":
                                os.kill(pid, signal.SIGKILL)
                            elif case == "worker-hang":
                                os.kill(pid, signal.SIGSTOP)
                if active and ctrl in ready:
                    packet = ctrl.recv(2048)
                    if not packet:
                        active = False
                        continue
                    msg = json.loads(packet)
                    if msg.get("action") == "stop":
                        active = False
                        continue
                    if case == "echo":
                        ctrl.send(packet)
                        continue
                    packet = json.dumps(
                        {"op": msg["prompt"], "ticket": msg["ticket"]}
                    ).encode()
                    if msg["prompt"] == "hold":
                        holds += 1
                        if case == "old-hold":
                            ctrl.send(old)
                            continue
                        if holds == 2 and case == "duplicate":
                            ctrl.send(prev)
                            continue
                        if case == "oversize":
                            ctrl.send(packet + b" " * 600)
                            continue
                        if holds == 4:
                            if case == "release":
                                ctrl.send(b'{"op":"release"}')
                                continue
                            if case == "disconnect":
                                ctrl.close()
                                active = False
                                continue
                            if case == "silent":
                                continue
                        prev = packet
                    ctrl.send(packet)
            try:
                output = pending.result()
            except RuntimeError as e:
                if case != "disabled" or str(e) != "wheel output disabled":
                    raise
                output = "disabled"
    finally:
        ctrl.close()
        peer.close()
        os.close(master)
        os.close(uart)

    run = [(e["us"], e["raw"].encode()) for e in events if e["kind"] == "tx"]
    require(
        [line for _, line in run] == [line for _, line in physical],
        "UART trace mismatch",
    )
    require(
        run and run[-1][1] == ZERO and all(p == FORWARD for _, p in run[:-1]),
        "stop missing",
    )
    n = len(run) - 1
    if case in ("disabled", "old-hold", "oversize", "frozen", "missing-axis", "echo"):
        require(n == 0, f"{case} sent a nonzero write")
    else:
        require(1 <= n <= 7, f"unexpected forward count {n}")
    duration = (run[-1][0] - run[0][0]) / 1000
    require(
        duration < 380
        and all(b[0] - a[0] >= 44_000 for a, b in itertools.pairwise(run[:-1])),
        f"timing {duration}",
    )
    if case in ("worker-hang", "lost-feedback", "worker-kill"):
        require(n <= 3 and duration < 155, "failed to stop on local failure")
    if case in ("silent", "stuck", "lost-feedback"):
        log = next(e["raw"] for e in events if e["kind"] == "worker_trace")
        end = json.loads(log.splitlines()[-1])
        require(
            end["delivered"] and end["decision"]["action"] == "stop",
            "lost the worker decision when the guard deadline fired",
        )
    print(f"{case:16} {output:20} {n} forwards, {duration:.1f} ms to zero", flush=True)
    return output, prev


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("worker", type=pathlib.Path)
    args = parser.parse_args()
    worker = args.worker.resolve(strict=True)
    old = None
    cases = {
        "release": ["released"],
        "old-hold": ["unexpected_reply"],
        "duplicate": ["unexpected_reply"],
        "disconnect": ["disconnected"],
        "silent": ["lease_expired", "guard_deadline"],
        "stuck": ["duration_limit", "guard_deadline"],
        "disabled": ["disabled"],
        "oversize": ["invalid_input"],
        "worker-kill": ["worker_exit"],
        "worker-hang": ["guard_deadline"],
        "lost-feedback": ["guard_feedback_gap", "stale_feedback"],
        "echo": ["invalid_input"],
        "frozen": ["frozen_imu"],
        "missing-axis": ["invalid_feedback"],
    }
    for case, allowed in cases.items():
        output, prev = exercise(worker, case, old)
        require(output in allowed, f"{case} expected {allowed}, got {output}")
        if case == "release":
            old = prev


if __name__ == "__main__":
    main()
