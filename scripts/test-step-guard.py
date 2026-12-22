"""Linux virtual-PTY integration tests for bounded single-step moves (`step_guard.py`)."""

import argparse
import concurrent.futures
import json
import os
import pathlib
import pty
import select
import signal
import socket
import tty

from step_guard import ZERO, StepGuard, check_settled_at_rest, ld19_crc8, require, us


def synthetic_ld19_revolution(front_mm, surround_mm=1200):
    """Build two consecutive 36-packet LD19 revolutions so Ld19Framer emits a complete wrap."""
    out = bytearray()
    for rev in range(2):
        for step in range(36):
            sa = step * 10.0
            ea = sa + 9.1667
            pkt = bytearray(47)
            pkt[0] = 0x54
            pkt[1] = 0x2C
            pkt[2:4] = (3600).to_bytes(2, "little")
            pkt[4:6] = int(round(sa * 100)).to_bytes(2, "little")
            for i in range(12):
                ang = (sa + (ea - sa) * i / 11.0) % 360.0
                b = (ang - 270.0 + 180.0) % 360.0 - 180.0
                r_mm = front_mm if abs(b) <= 35.0 else surround_mm
                pos = 6 + i * 3
                pkt[pos : pos + 2] = int(r_mm).to_bytes(2, "little")
                pkt[pos + 2] = 210
            pkt[42:44] = int(round(ea * 100)).to_bytes(2, "little")
            pkt[44:46] = (rev * 100 + step).to_bytes(2, "little")
            pkt[46] = ld19_crc8(pkt[:46])
            out.extend(pkt)
    return bytes(out)


def exercise(worker, case, move_spec):
    uart_m, uart_s = pty.openpty()
    lidar_m, lidar_s = pty.openpty()
    tty.setraw(uart_s)
    tty.setraw(lidar_s)
    os.set_blocking(uart_s, False)
    os.set_blocking(lidar_s, False)
    os.set_blocking(lidar_m, False)

    ctrl, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    events = []
    physical = []
    guard = StepGuard(uart_s, lidar_s, events, enabled=case != "disabled")

    clear_rev = synthetic_ld19_revolution(1200)
    blocked_rev = synthetic_ld19_revolution(185)

    start = due_fb = due_lidar = us()
    active = True
    acted = False
    holds = 0
    odl = 0.0
    odr = 0.0
    cur_l = 0.0
    cur_r = 0.0
    data = bytearray()
    output = None

    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(guard.run, worker, peer, move_spec)
            while not pending.done() or select.select([uart_m], [], [], 0)[0]:
                now = us()
                require(now - start < 4_000_000, f"{case}: hang")

                if now >= due_fb:
                    due_fb = now + 45_000
                    if abs(cur_l) > 0.01 or abs(cur_r) > 0.01:
                        odl += cur_l * 0.045 * 100.0
                        odr += cur_r * 0.045 * 100.0
                    # Match real ICM-20948 sign & scale: negative gz = clockwise right (-16.384 LSB/(deg/s)).
                    gz = int(round(-(cur_l - cur_r) / 0.31 * 57.2958 * 16.384))
                    msg = {
                        "T": 1001,
                        "L": round(cur_l, 3),
                        "R": round(cur_r, 3),
                        "odl": round(odl, 2),
                        "odr": round(odr, 2),
                        "v": 1215,
                        "ax": (now // 1000) % 1000,
                        "ay": -10,
                        "az": 8710,
                        "gx": 0,
                        "gy": 2,
                        "gz": gz,
                        "mx": -300,
                        "my": 120,
                        "mz": 1100,
                    }
                    os.write(uart_m, (json.dumps(msg) + "\r\n").encode("ascii"))

                if now >= due_lidar:
                    due_lidar = now + 95_000
                    if case == "obstacle-preflight":
                        payload = blocked_rev
                    elif case == "obstacle-midstep" and holds >= 3:
                        payload = blocked_rev
                    elif case == "stale-lidar" and holds >= 2:
                        payload = None
                    else:
                        payload = clear_rev
                    if payload is not None:
                        try:
                            os.write(lidar_m, payload)
                        except BlockingIOError:
                            pass

                ready = select.select(
                    [uart_m, ctrl] if active else [uart_m], [], [], 0.003
                )[0]
                if uart_m in ready:
                    data.extend(os.read(uart_m, 4096))
                    while b"\n" in data:
                        line, _, data = data.partition(b"\n")
                        packet = bytes(line + b"\n")
                        physical.append((us(), packet))
                        parsed = json.loads(packet.decode("ascii"))
                        require(parsed.get("T") == 1, f"unexpected command {parsed}")
                        cur_l = float(parsed["L"])
                        cur_r = float(parsed["R"])
                        if (abs(cur_l) > 0.01 or abs(cur_r) > 0.01) and not acted:
                            acted = True
                            if case == "worker-kill":
                                pid = next(
                                    e["raw"] for e in events if e["kind"] == "worker_pid"
                                )
                                os.kill(pid, signal.SIGKILL)

                if active and ctrl in ready:
                    try:
                        packet = ctrl.recv(2048)
                    except ConnectionResetError:
                        packet = b""
                    if not packet:
                        active = False
                        continue
                    msg = json.loads(packet)
                    if msg.get("action") == "stop":
                        active = False
                        continue
                    reply = json.dumps(
                        {"op": msg["prompt"], "ticket": msg["ticket"]}
                    ).encode("ascii")
                    if msg["prompt"] == "hold":
                        holds += 1
                        if holds == 3 and case == "release":
                            ctrl.send(b'{"op":"release"}')
                            continue
                        if holds == 3 and case == "disconnect":
                            ctrl.close()
                            active = False
                            continue
                    try:
                        ctrl.send(reply)
                    except (BrokenPipeError, ConnectionResetError):
                        active = False

            try:
                output = pending.result()
            except RuntimeError as e:
                if case != "disabled" or str(e) != "wheel output disabled":
                    raise
                output = "disabled"
    finally:
        ctrl.close()
        peer.close()
        os.close(uart_m)
        os.close(uart_s)
        os.close(lidar_m)
        os.close(lidar_s)

    tx = [(e["us"], e["raw"].encode("ascii")) for e in events if e["kind"] == "tx"]
    require(tx and tx[-1][1] == ZERO, f"{case}: missing final zero stop")
    drives = [json.loads(line.decode("ascii")) for _, line in tx[:-1]]

    if case in ("disabled", "obstacle-preflight"):
        require(len(drives) == 0, f"{case}: expected 0 nonzero drives, got {len(drives)}")
    else:
        require(len(drives) >= 1, f"{case}: expected >= 1 drive write")
        for d in drives:
            require(abs(d["L"]) <= 0.215 and abs(d["R"]) <= 0.215, f"speed cap exceeded: {d}")
            if case == "pivot-right":
                require(d["L"] > 0 and d["R"] < 0, f"expected right pivot, got {d}")
            elif case == "pivot-left":
                require(d["L"] < 0 and d["R"] > 0, f"expected left pivot, got {d}")
            elif move_spec.startswith("forward:"):
                require(d["L"] > 0 and d["R"] > 0, f"expected forward, got {d}")

    print(f"{case:19} {move_spec:13} {output:18} {len(drives)} drive writes", flush=True)
    return output


def test_settle_checker():
    quiet = [{"L": 0.0, "R": 0.0, "odl": 12, "odr": -5} for _ in range(5)]
    require(check_settled_at_rest(quiet, 5), "5 quiet samples should settle")
    require(not check_settled_at_rest(quiet[:4], 5), "4 samples insufficient")
    chatter = quiet[:-1] + [{"L": -0.0299, "R": 0.0, "odl": 12, "odr": -5}]
    require(not check_settled_at_rest(chatter, 5), "nonzero speed must fail settle")
    creep = quiet[:-1] + [{"L": 0.0, "R": 0.0, "odl": 13, "odr": -5}]
    require(not check_settled_at_rest(creep, 5), "odometer creep must fail settle")


def main():
    test_settle_checker()
    parser = argparse.ArgumentParser()
    parser.add_argument("worker", type=pathlib.Path)
    args = parser.parse_args()
    worker = args.worker.resolve(strict=True)
    cases = [
        ("pivot-right", "pivot:45", ["target_reached"]),
        ("pivot-left", "pivot:-30", ["target_reached"]),
        ("forward-ok", "forward:0.08", ["target_reached"]),
        ("obstacle-preflight", "forward:0.10", ["obstacle_veto"]),
        ("obstacle-midstep", "forward:0.20", ["obstacle_veto", "guard_obstacle_veto"]),
        ("stale-lidar", "forward:0.20", ["stale_lidar", "guard_stale_lidar"]),
        ("release", "forward:0.20", ["released"]),
        ("disconnect", "forward:0.20", ["disconnected"]),
        ("worker-kill", "forward:0.20", ["worker_exit"]),
        ("disabled", "pivot:45", ["disabled"]),
    ]
    for case, move_spec, allowed in cases:
        output = exercise(worker, case, move_spec)
        require(output in allowed, f"{case}: expected {allowed}, got {output}")


if __name__ == "__main__":
    main()
