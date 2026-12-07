#!/usr/bin/env python3
"""Find the servo bus: pushed to the robot by the web flasher and run there as
  python3 /tmp/microduck-probe.py
One JSON line per serial port, then a line {"done": true}:
  {"port": "/dev/ttyS9", "configured": true, "in_use_by": "robotd", "servos": [10, 11, ...], "error": null}

Candidates are the serial ports backed by hardware (/sys/class/tty/<name>/device), minus the
kernel console (console= on the command line, and every ttyFIQ*). A port another process holds
open is reported, never opened: when that is robotd on its configured port, the bus is already
known to work. Every other port is opened at 1 Mbaud (the HD1910 bus) and each servo ID of the
MicroDuck (and the bus IMU, 200) is pinged once with the FeeTech protocol v1 PING instruction —
6 bytes per ID, no register is read or written.
"""
import glob
import json
import os
import re
import select
import termios
import time

IDS = [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 200]
CONFIGS = ["/etc/robot/robotd.toml", "/var/lib/robot/robotd.toml"]  # the second overrides


def configured_port():
    port = None
    for path in CONFIGS:
        try:
            text = open(path).read()
        except OSError:
            continue
        section = None
        for line in text.splitlines():
            m = re.match(r"\s*\[([^\]]+)\]", line)
            if m:
                section = m.group(1).strip()
                continue
            m = re.match(r'\s*port\s*=\s*"([^"]*)"', line)
            if m and section == "bus":
                port = m.group(1)
    return port


def consoles():
    try:
        cmdline = open("/proc/cmdline").read()
    except OSError:
        cmdline = ""
    return {c.split(",")[0] for c in re.findall(r"console=(\S+)", cmdline)}


def holders(dev):
    """Names of the processes that have dev open (needs root to see other users' processes)."""
    real = os.path.realpath(dev)
    names = set()
    for fd in glob.glob("/proc/[0-9]*/fd/*"):
        try:
            if os.path.realpath(fd) == real:
                pid = fd.split("/")[2]
                names.add(open(f"/proc/{pid}/comm").read().strip())
        except OSError:
            pass
    return sorted(names)


def candidates():
    skip = consoles()
    out = []
    for path in sorted(glob.glob("/sys/class/tty/*/device")):
        name = path.split("/")[4]
        if name in skip or name.startswith("ttyFIQ") or not name.startswith("tty"):
            continue
        try:  # 8250 placeholders with no UART behind them report type 0 (PORT_UNKNOWN)
            if open(f"/sys/class/tty/{name}/type").read().strip() == "0":
                continue
        except OSError:
            pass
        if os.path.exists(f"/dev/{name}"):
            out.append(f"/dev/{name}")
    return out


def ping_all(dev):
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0                                                  # iflag: raw
        attrs[1] = 0                                                  # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL       # cflag
        attrs[3] = 0                                                  # lflag
        attrs[4] = attrs[5] = termios.B1000000
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        found = []
        for sid in IDS:
            termios.tcflush(fd, termios.TCIOFLUSH)
            os.write(fd, bytes([0xFF, 0xFF, sid, 0x02, 0x01, (~(sid + 0x03)) & 0xFF]))
            buf = b""
            end = time.monotonic() + 0.03
            while time.monotonic() < end:
                r, _, _ = select.select([fd], [], [], max(0.0, end - time.monotonic()))
                if r:
                    try:
                        buf += os.read(fd, 64)
                    except BlockingIOError:
                        pass
                # a half-duplex bus echoes our own packet first; look for the reply after it
                i = buf.find(bytes([0xFF, 0xFF, sid, 0x02]), 0)
                while i >= 0 and len(buf) >= i + 6:
                    pkt = buf[i:i + 6]
                    if pkt[4] != 0x01 and (~sum(pkt[2:5])) & 0xFF == pkt[5]:
                        found.append(sid)
                        end = 0
                        break
                    i = buf.find(bytes([0xFF, 0xFF, sid, 0x02]), i + 1)
        return found
    finally:
        os.close(fd)


def main():
    conf = configured_port()
    ports = candidates()
    if conf and conf not in ports and os.path.exists(conf):
        ports.insert(0, conf)
    for dev in ports:
        row = {"port": dev, "configured": dev == conf, "in_use_by": None, "servos": [], "error": None}
        used = holders(dev)
        if used:
            row["in_use_by"] = ",".join(used)
        else:
            try:
                row["servos"] = ping_all(dev)
            except Exception as e:  # noqa: BLE001 — report and go on to the next port
                row["error"] = f"{type(e).__name__}: {e}"
        print(json.dumps(row), flush=True)
    print(json.dumps({"done": True, "configured": conf}), flush=True)


if __name__ == "__main__":
    main()
