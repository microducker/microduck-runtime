#!/usr/bin/env python3
"""CodexPad-S10 → a standard gamepad, so `padd` drives the robot from it like from any other pad.

The S10 is not a Bluetooth HID pad: it speaks CodexPad's own BLE protocol (one GATT notification
per change, 8 bytes: a 32-bit button mask, then left X, left Y, right X, right Y, 0..255, centre
0x80 — CodexPad's MIT-licensed codex_pad_bleak_lib). This connects to it with `bleak` and, while
it is connected, presents it to the kernel through /dev/uinput as an Xbox 360 pad: the same event
codes the xpad driver gives one, so gilrs in `padd` maps it with its stock mapping and the buttons
mean what `padd`'s table says (Cross = A, Circle = B, Square = X, Triangle = Y, L1/R1 = bumpers,
L2/R2 = triggers, D-pad = D-pad, Select/Start/Home = Back/Start/Guide).

Which pad: the first time, hold **Start + Cross** on the S10 until its blue light stays on; its
address is remembered (/var/lib/robot/s10-pad.address) and from then on switching it on is
enough. Holding Start + Cross on another S10 takes that one instead.

When the pad goes away the virtual pad is removed too, so `padd` sees the pad lost (and sits the
robot down, its own rule), not a pad whose sticks froze.

  s10-pad.py              the service (s10-pad.service)
  s10-pad.py --show       print what the pad sends, for checking a pad (stop the service first)
  s10-pad.py --forget     forget the remembered pad
"""
import argparse
import asyncio
import json
import os
import struct
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "vendor")]  # -I leaves the script's own folder out
import bleak  # noqa: E402  (vendored: bleak, dbus_fast, typing_extensions)
from vpad import VirtualPad  # noqa: E402  (next to this file, shared with duck-ble)

STATE = "/var/lib/robot/s10-pad.address"
INPUTS = "0000ffa1-0000-1000-8000-00805f9b34fb"
PAIR_MASK = (1 << 15) | (1 << 6)  # Start + Cross(A)
HEADER = b"CodexPad"


def log(event, **kw):
    print(json.dumps({"event": event, **kw}, ensure_ascii=False), flush=True)


def remembered():
    try:
        return open(STATE).read().strip().upper() or None
    except OSError:
        return None


def remember(address):
    os.makedirs(os.path.dirname(STATE), exist_ok=True)
    tmp = STATE + ".tmp"
    with open(tmp, "w") as f:
        f.write(address + "\n")
    os.replace(tmp, STATE)


def held_mask(adv):
    """The buttons an S10 says are held, from its advertisement (CodexPad manufacturer data)."""
    data = (adv.manufacturer_data or {}).get(0xFFFF)
    if not data or len(data) < 16 or data[:8] != HEADER:
        return None, 0
    mask, = struct.unpack_from("<I", data, 11)
    held_s = data[15]
    if data[8] > 1 and held_s < 1:   # firmware 2+: only count a combination held for 1 s
        return None, 0
    return mask, held_s


async def find_pad(want, timeout):
    """The pad to connect to: one holding Start + Cross (strongest signal wins), else the
    remembered one if it is advertising. None when neither is seen within `timeout`."""
    seen = await bleak.BleakScanner.discover(timeout=timeout, return_adv=True)
    pairing, known = None, None
    for address, (device, adv) in seen.items():
        if not (device.name or "").startswith("CodexPad-"):
            continue
        mask, _ = held_mask(adv)
        if mask == PAIR_MASK and (pairing is None or adv.rssi > pairing[1].rssi):
            pairing = (device, adv)
        if want and address.upper() == want:
            known = (device, adv)
    if pairing:
        return pairing[0], True
    if known:
        return known[0], False
    return None, False


async def session(device, show):
    pad = None if show else VirtualPad()
    queue = asyncio.Queue()
    lost = asyncio.Event()
    try:
        async with bleak.BleakClient(device, disconnected_callback=lambda _: lost.set(), timeout=20) as client:
            await client.start_notify(INPUTS, lambda _, data: queue.put_nowait(bytes(data)))
            log("connected", address=device.address, name=device.name)
            while not lost.is_set():
                getter = asyncio.ensure_future(queue.get())
                waiter = asyncio.ensure_future(lost.wait())
                done, _ = await asyncio.wait({getter, waiter}, return_when=asyncio.FIRST_COMPLETED)
                if getter not in done:
                    getter.cancel()
                    break
                waiter.cancel()
                data = getter.result()
                if len(data) != 8:
                    continue
                mask, lx, ly, rx, ry = struct.unpack("<IBBBB", data)
                if show:
                    print(f"buttons 0x{mask:05X}  L ({lx:3}, {ly:3})  R ({rx:3}, {ry:3})", flush=True)
                else:
                    pad.update(mask, lx, ly, rx, ry)
    finally:
        if pad:
            pad.close()
        log("disconnected", address=device.address)


async def serve(show):
    log("waiting", remembered=remembered(), pair_by="hold Start + Cross on the S10")
    while True:
        want = remembered()
        try:
            device, by_buttons = await find_pad(want, 2.0)
        except Exception as e:  # noqa: BLE001 — bluetoothd restarting, adapter down: retry
            log("scan_error", error=f"{type(e).__name__}: {e}")
            await asyncio.sleep(3)
            continue
        if device is None:
            continue
        if by_buttons and device.address.upper() != want:
            remember(device.address.upper())
            log("remembered", address=device.address.upper())
        try:
            await session(device, show)
        except Exception as e:  # noqa: BLE001
            log("session_error", address=device.address, error=f"{type(e).__name__}: {e}")
            await asyncio.sleep(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--show", action="store_true", help="print the pad's input instead of driving")
    ap.add_argument("--forget", action="store_true", help="forget the remembered pad")
    a = ap.parse_args()
    if a.forget:
        try:
            os.remove(STATE)
        except FileNotFoundError:
            pass
        print("forgotten; hold Start + Cross on the S10 to connect one")
        return 0
    try:
        asyncio.run(serve(a.show))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
