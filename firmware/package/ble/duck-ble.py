#!/usr/bin/env python3
"""duck-ble: a phone drives and sets up the robot over Bluetooth LE.

One GATT service, four characteristics (docs/蓝牙协议.md is the contract for the app):

  control   write without response, 8 bytes: the CodexPad-S10 frame (button mask u32 LE, then
            left X, left Y, right X, right Y, 0..255, centre 0x80). It feeds the same virtual
            Xbox pad the S10 bridge does, so `padd` drives the robot from it with the mapping,
            the D-pad modes, the holds and the pad-loss sit-down every other pad gets.
  command   write (with response) one JSON object; the answer comes back as a notification on
            the same characteristic. Only a short allowlist reaches robotd (COMMANDS below).
  status    read / notify, once a second: battery, health, whether the phone is driving, IP.
  wifi      write one JSON object (scan, connect, status); answers as notifications. Through
            NetworkManager (nmcli); a board without it says so.

Who may connect: every characteristic needs an encrypted link, so a phone has to pair (just
works) first. New phones can pair only while pairing is open — the first PAIR_WINDOW seconds
after this starts, or after `duck-ble.py --open-pairing` (the workbench button). A phone that
paired once reconnects any time.

Safety: if the phone stops sending control frames for STICK_TIMEOUT while connected, the sticks
and buttons are released (the robot stops walking, robotd's own deadman would too). When the
phone disconnects, the virtual pad is removed and `padd` treats it as a lost pad: the robot sits.

  duck-ble.py                    the service (duck-ble.service)
  duck-ble.py --open-pairing     let new phones pair for the next PAIR_WINDOW seconds
"""
import argparse
import asyncio
import json
import os
import shutil
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "vendor")]  # -I leaves the script's own folder out
from dbus_fast import BusType, DBusError, Variant  # noqa: E402  (vendored)
from dbus_fast.aio import MessageBus  # noqa: E402
from dbus_fast.service import PropertyAccess, ServiceInterface, dbus_method, dbus_property  # noqa: E402

UUID_BASE = "-4f92-4472-a4f0-c2cffc15cafb"
SERVICE_UUID = "d0c00001" + UUID_BASE
CONTROL_UUID = "d0c00002" + UUID_BASE
COMMAND_UUID = "d0c00003" + UUID_BASE
STATUS_UUID = "d0c00004" + UUID_BASE
WIFI_UUID = "d0c00005" + UUID_BASE

APP = "/org/microduck/ble"
# Outside APP: BlueZ reads every object under the application path as GATT.
ADV = "/org/microduck/adv0"
AGENT = "/org/microduck/agent"
BLUEZ = "org.bluez"

PAIR_WINDOW = 300          # seconds new phones may pair after start / --open-pairing
STICK_TIMEOUT = 0.5        # no control frame for this long: release sticks and buttons
NOTIFY_MAX = 180           # bytes per notification; the app asks for an MTU of at least 185
ROBOTD = os.environ.get("ROBOTD_SOCKET", "/run/robotd.sock")
PAIR_FILE = "/run/duck-ble/open-pairing"   # written by --open-pairing, read by the service
CENTRE = bytes([0x80, 0x80, 0x80, 0x80])


def log(event, **kw):
    print(json.dumps({"event": event, **kw}, ensure_ascii=False), flush=True)


def compact(obj):
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode()


# ------------------------------------------------------------------ robotd

async def robotd_call(method, params=None, timeout=3.0):
    """One JSON-RPC call on robotd's socket; returns (result, error)."""
    try:
        reader, writer = await asyncio.wait_for(asyncio.open_unix_connection(ROBOTD), timeout)
    except (OSError, asyncio.TimeoutError) as e:
        return None, f"robotd not reachable: {e}"
    try:
        req = {"jsonrpc": "2.0", "id": 1, "method": method}
        if params is not None:
            req["params"] = params
        writer.write(json.dumps(req).encode() + b"\n")
        await writer.drain()
        end = time.monotonic() + timeout
        while True:
            line = await asyncio.wait_for(reader.readline(), max(0.01, end - time.monotonic()))
            if not line:
                return None, "robotd closed the connection"
            msg = json.loads(line)
            if msg.get("id") != 1:
                continue  # a notification
            if "error" in msg:
                err = msg["error"]
                return None, err.get("message", str(err)) if isinstance(err, dict) else str(err)
            return msg.get("result"), None
    except (asyncio.TimeoutError, ValueError, OSError) as e:
        return None, f"robotd: {type(e).__name__}"
    finally:
        writer.close()


def _volume(v):
    v = int(v)
    if not 0 <= v <= 100:
        raise ValueError("volume is 0..100")
    return "robot.setVolume", {"volume": v}


def _enable(v):
    if v == "toggle":
        return "robot.enable", {"on": False, "toggle": True}
    return "robot.enable", {"on": bool(v), "toggle": False}


# The whole of what the command characteristic can ask robotd. One key per request; its value is
# the argument. Anything else is refused here, before robotd sees it.
COMMANDS = {
    "do": lambda v: ("robot.do", {"skill": str(v)}),      # a skill by name, e.g. "roulade"
    "sit": lambda v: ("robot.do", {"skill": "sit_toggle"}),  # sit <-> stand (the pad's A)
    "enable": _enable,                                     # policy on / off / "toggle"
    "init": lambda v: ("robot.init", None),                # stand to the home pose, stiff
    "rest": lambda v: ("robot.rest", None),                # sit, rest pose
    "volume": _volume,
    "skills": lambda v: ("robot.skills", None),            # what "do" accepts
    "health": lambda v: ("robot.health", None),
}


def shorten(method, result):
    """robotd's answer cut to what fits in notifications and what a phone needs."""
    if method == "robot.skills" and isinstance(result, dict):
        names = [s.get("name") for s in result.get("skills", []) if isinstance(s, dict)]
        return {"skills": [n for n in names if n] + list(result.get("built_in", []))}
    if method == "robot.health" and isinstance(result, dict):
        return health_summary(result)
    if method in ("robot.setVolume",) and isinstance(result, dict):
        return {"volume": result.get("volume")}
    return {}


def health_summary(h):
    out = {"ok": bool(h.get("healthy"))}
    if h.get("reason"):
        out["why"] = str(h["reason"])[:80]
    bat = h.get("battery")
    if isinstance(bat, dict):
        out["bat"] = round(bat.get("percent", 0))
        out["v"] = round(bat.get("volts", 0), 2)
    return out


def chunks(answer):
    """One answer as notifications of at most NOTIFY_MAX bytes each. A list too long for one is
    split, every piece but the last marked "more": true."""
    data = compact(answer)
    if len(data) <= NOTIFY_MAX:
        return [data]
    key = next((k for k, v in answer.items() if isinstance(v, list)), None)
    if key is None:
        return [compact({k: answer[k] for k in ("id", "ok") if k in answer} | {"error": "answer too long"})]
    base = {k: v for k, v in answer.items() if k != key}
    out, part = [], []
    for item in answer[key]:
        trial = compact(base | {key: part + [item], "more": True})
        if len(trial) > NOTIFY_MAX and part:
            out.append(compact(base | {key: part, "more": True}))
            part = []
        part.append(item)
    out.append(compact(base | {key: part}))
    return out


async def run_command(text):
    """One command characteristic write -> the answer to notify."""
    try:
        req = json.loads(text)
        if not isinstance(req, dict):
            raise ValueError
    except ValueError:
        return {"ok": False, "error": "not a JSON object"}
    rid = req.pop("id", None)
    head = {"id": rid} if rid is not None else {}
    keys = [k for k in req if k in COMMANDS]
    if len(keys) != 1:
        return head | {"ok": False, "error": f"one of {sorted(COMMANDS)}"}
    try:
        method, params = COMMANDS[keys[0]](req[keys[0]])
    except (ValueError, TypeError) as e:
        return head | {"ok": False, "error": str(e)}
    result, err = await robotd_call(method, params)
    if err:
        return head | {"ok": False, "error": err[:120]}
    if isinstance(result, dict) and result.get("accepted") is False:
        return head | {"ok": False, "error": str(result.get("reason") or "refused")[:120]}
    return head | {"ok": True} | shorten(method, result)


# ------------------------------------------------------------------ wifi (NetworkManager)

def nmcli(*args, timeout=30):
    try:
        p = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return 124, "", f"no answer from NetworkManager in {timeout} s"
    except OSError as e:
        return 127, "", str(e)
    return p.returncode, p.stdout, (p.stderr or p.stdout).strip()


def nm_split(line):
    """nmcli -t fields: ':' separated, '\\:' an escaped colon."""
    out, cur, esc = [], "", False
    for ch in line:
        if esc:
            cur += ch
            esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            out.append(cur)
            cur = ""
        else:
            cur += ch
    out.append(cur)
    return out


def ipv4():
    try:
        out = subprocess.run(["ip", "-4", "-o", "addr", "show", "scope", "global"],
                             capture_output=True, text=True, timeout=3).stdout
        for line in out.splitlines():
            parts = line.split()
            if "inet" in parts:
                return parts[parts.index("inet") + 1].split("/")[0]
    except (OSError, subprocess.SubprocessError):
        pass
    return None


def wifi_status():
    if not shutil.which("nmcli"):
        return {"wifi": "unsupported", "error": "no NetworkManager on this robot", "ip": ipv4()}
    _, out, _ = nmcli("-t", "-f", "ACTIVE,SSID", "dev", "wifi", timeout=10)
    ssid = next((nm_split(l)[1] for l in out.splitlines() if l.startswith("yes:")), None)
    return {"wifi": "connected" if ssid else "disconnected", "ssid": ssid, "ip": ipv4()}


def wifi_scan():
    if not shutil.which("nmcli"):
        return [{"wifi": "unsupported", "error": "no NetworkManager on this robot"}]
    code, out, err = nmcli("-t", "-f", "SSID,SIGNAL,SECURITY", "dev", "wifi", "list", "--rescan", "yes")
    if code != 0:
        return [{"scan": "error", "error": err[:120]}]
    best = {}
    for line in out.splitlines():
        f = nm_split(line)
        if len(f) < 3 or not f[0]:
            continue
        sig = int(f[1]) if f[1].isdigit() else 0
        if f[0] not in best or sig > best[f[0]]["sig"]:
            best[f[0]] = {"ssid": f[0], "sig": sig, "lock": bool(f[2] and f[2] != "--")}
    nets = sorted(best.values(), key=lambda n: -n["sig"])[:20]
    return nets + [{"scan": "done", "count": len(nets)}]


def wifi_connect(ssid, psk):
    if not shutil.which("nmcli"):
        return {"wifi": "unsupported", "error": "no NetworkManager on this robot"}
    args = ["dev", "wifi", "connect", ssid] + (["password", psk] if psk else [])
    code, _, err = nmcli(*args, timeout=45)
    if code != 0:
        return {"wifi": "failed", "ssid": ssid, "error": err[:120]}
    return {"wifi": "connected", "ssid": ssid, "ip": ipv4()}


def wifi_forget(ssid):
    if not shutil.which("nmcli"):
        return {"wifi": "unsupported", "error": "no NetworkManager on this robot"}
    code, _, err = nmcli("connection", "delete", "id", ssid, timeout=15)
    return {"forgot": ssid} if code == 0 else {"wifi": "failed", "error": err[:120]}


async def run_wifi(text):
    """One wifi characteristic write -> the notifications to send, in order."""
    try:
        req = json.loads(text)
        if not isinstance(req, dict):
            raise ValueError
    except ValueError:
        return [{"error": "not a JSON object"}]
    loop = asyncio.get_running_loop()
    if "scan" in req:
        return await loop.run_in_executor(None, wifi_scan)
    if "connect" in req:
        ssid = str(req["connect"])
        log("wifi_connect", ssid=ssid)  # never the passphrase
        return [await loop.run_in_executor(None, wifi_connect, ssid, str(req.get("psk") or ""))]
    if "forget" in req:
        return [await loop.run_in_executor(None, wifi_forget, str(req["forget"]))]
    if "status" in req:
        return [await loop.run_in_executor(None, wifi_status)]
    return [{"error": "one of connect, forget, scan, status"}]


# ------------------------------------------------------------------ the phone's virtual pad

class PhonePad:
    """Control frames in, the virtual pad out. Created on the first frame, removed when the phone
    that drives it disconnects; sticks released when frames stop arriving."""

    def __init__(self):
        self.pad = None
        self.device = None
        self.last = 0.0

    def frame(self, data, device):
        if len(data) != 8:
            return
        if self.pad is None:
            from vpad import VirtualPad
            try:
                self.pad = VirtualPad()
            except OSError as e:
                log("vpad_error", error=str(e))
                return
            log("driving", device=device)
        self.device = device
        self.last = time.monotonic()
        mask, lx, ly, rx, ry = struct.unpack("<IBBBB", bytes(data))
        self.pad.update(mask, lx, ly, rx, ry)

    def tick(self):
        if self.pad and self.last and time.monotonic() - self.last > STICK_TIMEOUT:
            self.pad.update(0, 0x80, 0x80, 0x80, 0x80)
            self.last = 0.0

    def gone(self, device):
        if self.pad and (device is None or device == self.device):
            self.pad.close()
            self.pad = None
            self.device = None
            log("stopped_driving", device=device)


# ------------------------------------------------------------------ GATT objects

def sender(options):
    dev = options.get("device")
    return dev.value if isinstance(dev, Variant) else None


class Service(ServiceInterface):
    def __init__(self, path):
        super().__init__("org.bluez.GattService1")
        self.path = path

    @dbus_property(access=PropertyAccess.READ)
    def UUID(self) -> "s":
        return SERVICE_UUID

    @dbus_property(access=PropertyAccess.READ)
    def Primary(self) -> "b":
        return True


class Characteristic(ServiceInterface):
    def __init__(self, path, uuid, flags, service, on_write=None, on_read=None):
        super().__init__("org.bluez.GattCharacteristic1")
        self.path, self.uuid, self.flags, self.service = path, uuid, flags, service
        self.on_write, self.on_read = on_write, on_read
        self.value = b""
        self.notifying = False

    @dbus_property(access=PropertyAccess.READ)
    def UUID(self) -> "s":
        return self.uuid

    @dbus_property(access=PropertyAccess.READ)
    def Service(self) -> "o":
        return self.service

    @dbus_property(access=PropertyAccess.READ)
    def Flags(self) -> "as":
        return self.flags

    @dbus_property(access=PropertyAccess.READ)
    def Value(self) -> "ay":
        return self.value

    @dbus_method()
    def ReadValue(self, options: "a{sv}") -> "ay":
        if self.on_read:
            self.value = self.on_read()
        offset = options.get("offset").value if "offset" in options else 0
        return self.value[offset:]

    @dbus_method()
    def WriteValue(self, value: "ay", options: "a{sv}"):
        if not self.on_write:
            raise DBusError("org.bluez.Error.NotSupported", "not writable")
        self.on_write(bytes(value), sender(options))

    @dbus_method()
    def StartNotify(self):
        self.notifying = True

    @dbus_method()
    def StopNotify(self):
        self.notifying = False

    def notify(self, data):
        self.value = bytes(data)
        if self.notifying:
            self.emit_properties_changed({"Value": self.value})


class Advertisement(ServiceInterface):
    def __init__(self, name):
        super().__init__("org.bluez.LEAdvertisement1")
        self.name = name

    @dbus_property(access=PropertyAccess.READ)
    def Type(self) -> "s":
        return "peripheral"

    @dbus_property(access=PropertyAccess.READ)
    def ServiceUUIDs(self) -> "as":
        return [SERVICE_UUID]

    @dbus_property(access=PropertyAccess.READ)
    def LocalName(self) -> "s":
        return self.name

    @dbus_property(access=PropertyAccess.READ)
    def Discoverable(self) -> "b":
        return True

    @dbus_method()
    def Release(self):
        log("advertisement_released")


class Agent(ServiceInterface):
    """Just-works pairing, accepted only while pairing is open."""

    def __init__(self, ble):
        super().__init__("org.bluez.Agent1")
        self.ble = ble

    def _gate(self, device):
        if not self.ble.pairing_open():
            log("pairing_refused", device=device)
            raise DBusError("org.bluez.Error.Rejected", "pairing is closed")
        log("pairing_accepted", device=device)

    @dbus_method()
    def Release(self):
        pass

    @dbus_method()
    def RequestAuthorization(self, device: "o"):
        self._gate(device)

    @dbus_method()
    def RequestConfirmation(self, device: "o", passkey: "u"):
        self._gate(device)

    @dbus_method()
    def AuthorizeService(self, device: "o", uuid: "s"):
        pass

    @dbus_method()
    def Cancel(self):
        pass


# ------------------------------------------------------------------ the service

class DuckBle:
    def __init__(self, bus, adapter):
        self.bus, self.adapter = bus, adapter
        self.pad = PhonePad()
        self.started = time.monotonic()
        svc = APP + "/service0"
        enc = ["encrypt-read", "encrypt-write"]
        self.service = Service(svc)
        self.control = Characteristic(svc + "/char0", CONTROL_UUID,
                                      ["write-without-response", "encrypt-write"], svc,
                                      on_write=self.on_control)
        self.command = Characteristic(svc + "/char1", COMMAND_UUID, ["write", "notify"] + enc, svc,
                                      on_write=self.on_command)
        self.status = Characteristic(svc + "/char2", STATUS_UUID, ["read", "notify", "encrypt-read"], svc,
                                     on_read=self.status_bytes)
        self.wifi = Characteristic(svc + "/char3", WIFI_UUID, ["write", "notify"] + enc, svc,
                                   on_write=self.on_wifi)
        self.health = {}
        self.ip = None
        self.busy_wifi = False

    def pairing_open(self):
        if time.monotonic() - self.started < PAIR_WINDOW:
            return True
        try:
            return time.time() < float(open(PAIR_FILE).read().strip())
        except (OSError, ValueError):
            return False

    # writes ---------------------------------------------------------------
    def on_control(self, data, device):
        self.pad.frame(data, device)

    def on_command(self, data, device):
        async def go():
            answer = await run_command(data.decode("utf-8", "replace"))
            for piece in chunks(answer):
                self.command.notify(piece)
        asyncio.ensure_future(go())

    def on_wifi(self, data, device):
        if self.busy_wifi:
            self.wifi.notify(compact({"error": "busy"}))
            return
        self.busy_wifi = True

        async def go():
            try:
                for answer in await run_wifi(data.decode("utf-8", "replace")):
                    for piece in chunks(answer):
                        self.wifi.notify(piece)
            finally:
                self.busy_wifi = False
        asyncio.ensure_future(go())

    # status ---------------------------------------------------------------
    def status_bytes(self):
        s = dict(self.health)
        s["drive"] = self.pad.pad is not None
        s["ip"] = self.ip
        s["pair"] = self.pairing_open()
        return compact(s)[:NOTIFY_MAX]

    async def status_loop(self):
        n = 0
        while True:
            self.pad.tick()
            if n % 10 == 0:
                result, err = await robotd_call("robot.health", timeout=1.0)
                self.health = health_summary(result) if result else {"ok": False, "why": (err or "")[:80]}
                if n % 50 == 0:
                    self.ip = await asyncio.get_running_loop().run_in_executor(None, ipv4)
                if self.status.notifying:
                    self.status.notify(self.status_bytes())
            n += 1
            await asyncio.sleep(0.1)

    # bluez ----------------------------------------------------------------
    async def iface(self, path, name):
        intro = await self.bus.introspect(BLUEZ, path)
        return self.bus.get_proxy_object(BLUEZ, path, intro).get_interface(name)

    async def start(self, name):
        for obj in (self.service, self.control, self.command, self.status, self.wifi):
            self.bus.export(obj.path, obj)
        self.bus.export(ADV, Advertisement(name))
        self.bus.export(AGENT, Agent(self))

        props = await self.iface(self.adapter, "org.freedesktop.DBus.Properties")
        a = "org.bluez.Adapter1"
        await props.call_set(a, "Powered", Variant("b", True))
        await props.call_set(a, "PairableTimeout", Variant("u", PAIR_WINDOW))
        await props.call_set(a, "Pairable", Variant("b", True))

        agents = await self.iface("/org/bluez", "org.bluez.AgentManager1")
        await agents.call_register_agent(AGENT, "NoInputNoOutput")
        try:
            await agents.call_request_default_agent(AGENT)
        except DBusError as e:
            log("agent_not_default", error=str(e))

        gatt = await self.iface(self.adapter, "org.bluez.GattManager1")
        await gatt.call_register_application(APP, {})
        adv = await self.iface(self.adapter, "org.bluez.LEAdvertisingManager1")
        await adv.call_register_advertisement(ADV, {})
        self.bus.add_message_handler(self.on_signal)
        await self.bus.call(_match_rule("type='signal',interface='org.freedesktop.DBus.Properties',"
                                        "member='PropertiesChanged',arg0='org.bluez.Device1'"))
        log("advertising", name=name, service=SERVICE_UUID, pairing_window_s=PAIR_WINDOW)

    def on_signal(self, msg):
        if msg.member != "PropertiesChanged" or not msg.path or not msg.body:
            return
        if msg.body[0] != "org.bluez.Device1":
            return
        changed = msg.body[1]
        if "Connected" in changed and not changed["Connected"].value:
            self.pad.gone(msg.path)
            log("disconnected", device=msg.path)
        elif "Connected" in changed:
            log("connected", device=msg.path)
        if "Paired" in changed and changed["Paired"].value:
            # Open pairing is single-use: once a phone has bonded, close the window again.
            try:
                os.remove(PAIR_FILE)
            except OSError:
                pass


def _match_rule(rule):
    from dbus_fast import Message
    return Message(destination="org.freedesktop.DBus", path="/org/freedesktop/DBus",
                   interface="org.freedesktop.DBus", member="AddMatch", signature="s", body=[rule])


async def find_adapter(bus):
    intro = await bus.introspect(BLUEZ, "/")
    om = bus.get_proxy_object(BLUEZ, "/", intro).get_interface("org.freedesktop.DBus.ObjectManager")
    objects = await om.call_get_managed_objects()
    for path, ifaces in sorted(objects.items()):
        if "org.bluez.Adapter1" in ifaces and "org.bluez.GattManager1" in ifaces:
            addr = ifaces["org.bluez.Adapter1"]["Address"].value
            return path, addr
    return None, None


def robot_name(addr):
    try:
        name = open("/var/lib/robot/duck-ble.name").read().strip()
        if name:
            return name[:20]
    except OSError:
        pass
    return "MicroDuck-" + addr.replace(":", "")[-4:].upper()


async def serve():
    while True:
        try:
            bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
            adapter, addr = await find_adapter(bus)
            if not adapter:
                log("no_adapter")
                bus.disconnect()
                await asyncio.sleep(5)
                continue
            ble = DuckBle(bus, adapter)
            await ble.start(robot_name(addr))
            status = asyncio.ensure_future(ble.status_loop())
            await bus.wait_for_disconnect()
            status.cancel()
            ble.pad.gone(None)
            log("bus_lost")
        except Exception as e:  # noqa: BLE001 — bluetoothd restarting: start over
            log("start_error", error=f"{type(e).__name__}: {e}")
        await asyncio.sleep(3)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--open-pairing", action="store_true",
                    help=f"let new phones pair for {PAIR_WINDOW} s (and make the adapter pairable)")
    a = ap.parse_args()
    if a.open_pairing:
        os.makedirs(os.path.dirname(PAIR_FILE), exist_ok=True)
        with open(PAIR_FILE, "w") as f:
            f.write(f"{time.time() + PAIR_WINDOW:.0f}\n")
        subprocess.run(["bluetoothctl", "pairable", "on"], capture_output=True, timeout=10)
        print(f"新手机可以在 {PAIR_WINDOW // 60} 分钟内配对；配上一台后自动关闭。")
        return 0
    try:
        asyncio.run(serve())
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
