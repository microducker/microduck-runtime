#!/usr/bin/env python3
"""Drive the robot without a gamepad: stream one twist to robotd, then stop.

    ./duck-drive.py VX VY VYAW SECONDS        e.g.  ./duck-drive.py 0.1 0 0 3

VX, VY in m/s (forward, left), VYAW in rad/s (positive turns left), the robot's trunk frame.
Sends `robot.move` notifications at 20 Hz to /run/robotd.sock (newline-delimited JSON-RPC 2.0,
duck_ipc_proto), then a zero twist. robotd zeroes the twist by itself 500 ms after the last one
arrives ([safety] deadman_ms), so if this process dies the robot stops walking and keeps
standing under the policy; it does not go limp.

The policy must already be driving: `robotctl robot enable`. Values outside what the HD1910
velstand was trained on (|vx| <= 0.4, |vy| <= 0.3, |vyaw| <= 1.0) are refused; robotd itself
does not bound a robot.move. Needs the `robot` group or sudo, like robotctl.
"""

import json
import os
import signal
import socket
import sys
import time

SOCKET = os.environ.get("ROBOTD_SOCKET", "/run/robotd.sock")  # robotd --socket
LIMITS = (0.4, 0.3, 1.0)
HZ = 20


def main() -> int:
    if len(sys.argv) != 5:
        print(__doc__.strip().splitlines()[2], file=sys.stderr)
        return 2
    try:
        vx, vy, vyaw, seconds = (float(a) for a in sys.argv[1:])
    except ValueError:
        print("VX VY VYAW SECONDS must be numbers", file=sys.stderr)
        return 2
    for value, limit, name in zip((vx, vy, vyaw), LIMITS, ("vx", "vy", "vyaw")):
        if abs(value) > limit:
            print(f"{name} = {value} is outside the trained range ±{limit}", file=sys.stderr)
            return 2
    if not 0 < seconds <= 30:
        print("SECONDS must be in (0, 30]", file=sys.stderr)
        return 2

    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.connect(SOCKET)

    def send(x: float, y: float, yaw: float) -> None:
        line = {"jsonrpc": "2.0", "method": "robot.move", "params": {"vx": x, "vy": y, "vyaw": yaw}}
        sock.sendall((json.dumps(line) + "\n").encode())

    stop = False

    def on_signal(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        end = time.monotonic() + seconds
        while not stop and time.monotonic() < end:
            send(vx, vy, vyaw)
            time.sleep(1.0 / HZ)
    finally:
        for _ in range(3):
            send(0.0, 0.0, 0.0)
            time.sleep(1.0 / HZ)
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
