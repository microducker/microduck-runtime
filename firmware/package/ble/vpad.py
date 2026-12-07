"""The virtual gamepad both Bluetooth bridges feed: an Xbox 360 pad on /dev/uinput.

Same event codes the xpad driver gives a real one, so gilrs in `padd` maps it with its stock
mapping. The input is the CodexPad-S10 frame — a 32-bit button mask and four 0..255 stick bytes,
centre 0x80 — which is also what the phone sends to duck-ble, so one table serves both.
"""
import fcntl
import os
import struct

# S10 button bits (codex_pad.py)
UP, DOWN, LEFT, RIGHT = 1 << 0, 1 << 1, 1 << 2, 1 << 3
SQUARE, TRIANGLE, CROSS, CIRCLE = 1 << 4, 1 << 5, 1 << 6, 1 << 7
L1, L2, L3, R1, R2, R3 = 1 << 8, 1 << 9, 1 << 10, 1 << 11, 1 << 12, 1 << 13
SELECT, START, HOME = 1 << 14, 1 << 15, 1 << 16

# linux/input-event-codes.h
EV_SYN, EV_KEY, EV_ABS = 0, 1, 3
BTN_A, BTN_B, BTN_X, BTN_Y = 0x130, 0x131, 0x133, 0x134
BTN_TL, BTN_TR, BTN_SELECT, BTN_START, BTN_MODE, BTN_THUMBL, BTN_THUMBR = (
    0x136, 0x137, 0x13A, 0x13B, 0x13C, 0x13D, 0x13E)
ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_HAT0X, ABS_HAT0Y = 0, 1, 2, 3, 4, 5, 0x10, 0x11

KEYS = [(CROSS, BTN_A), (CIRCLE, BTN_B), (SQUARE, BTN_X), (TRIANGLE, BTN_Y), (L1, BTN_TL),
        (R1, BTN_TR), (SELECT, BTN_SELECT), (START, BTN_START), (HOME, BTN_MODE),
        (L3, BTN_THUMBL), (R3, BTN_THUMBR)]
STICK = (-32768, 32767, 16, 128)   # min, max, fuzz, flat — as xpad reports them
TRIGGER = (0, 255, 0, 0)
HAT = (-1, 1, 0, 0)
ABSES = [(ABS_X, STICK), (ABS_Y, STICK), (ABS_Z, TRIGGER), (ABS_RX, STICK), (ABS_RY, STICK),
         (ABS_RZ, TRIGGER), (ABS_HAT0X, HAT), (ABS_HAT0Y, HAT)]

# uinput ioctls (linux/uinput.h), 64-bit
UI_DEV_CREATE, UI_DEV_DESTROY = 0x5501, 0x5502
UI_DEV_SETUP, UI_ABS_SETUP = 0x405C5503, 0x401C5504
UI_SET_EVBIT, UI_SET_KEYBIT, UI_SET_ABSBIT = 0x40045564, 0x40045565, 0x40045567


class VirtualPad:
    """An Xbox 360 pad on /dev/uinput (USB 045e:028e, version 0x0114, the xpad driver's codes)."""

    def __init__(self):
        self.fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_KEY)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_ABS)
        for _, code in KEYS:
            fcntl.ioctl(self.fd, UI_SET_KEYBIT, code)
        for code, (lo, hi, fuzz, flat) in ABSES:
            fcntl.ioctl(self.fd, UI_SET_ABSBIT, code)
            fcntl.ioctl(self.fd, UI_ABS_SETUP, struct.pack("<H2xiiiiii", code, 0, lo, hi, fuzz, flat, 0))
        name = b"Microsoft X-Box 360 pad"
        fcntl.ioctl(self.fd, UI_DEV_SETUP, struct.pack("<HHHH80sI", 0x03, 0x045E, 0x028E, 0x0114, name, 0))
        fcntl.ioctl(self.fd, UI_DEV_CREATE)
        self.last = {}

    def emit(self, etype, code, value):
        if self.last.get((etype, code)) == value:
            return False
        self.last[(etype, code)] = value
        os.write(self.fd, struct.pack("llHHi", 0, 0, etype, code, value))
        return True

    def update(self, mask, lx, ly, rx, ry):
        changed = False
        for bit, code in KEYS:
            changed |= self.emit(EV_KEY, code, 1 if mask & bit else 0)
        stick = lambda v: max(-32768, min(32767, (v - 0x80) * 256))  # noqa: E731
        for code, v in ((ABS_X, lx), (ABS_Y, ly), (ABS_RX, rx), (ABS_RY, ry)):
            changed |= self.emit(EV_ABS, code, stick(v))
        changed |= self.emit(EV_ABS, ABS_Z, 255 if mask & L2 else 0)
        changed |= self.emit(EV_ABS, ABS_RZ, 255 if mask & R2 else 0)
        changed |= self.emit(EV_ABS, ABS_HAT0X, (1 if mask & RIGHT else 0) - (1 if mask & LEFT else 0))
        changed |= self.emit(EV_ABS, ABS_HAT0Y, (1 if mask & DOWN else 0) - (1 if mask & UP else 0))
        if changed:
            os.write(self.fd, struct.pack("llHHi", 0, 0, EV_SYN, 0, 0))

    def close(self):
        try:
            fcntl.ioctl(self.fd, UI_DEV_DESTROY)
        finally:
            os.close(self.fd)
