#!/bin/sh
# Pair a standard Bluetooth gamepad (Xbox, DualSense, Switch "Pro Controller") for padd.
#   sudo pad-pair.sh              find the one pad in pairing mode and pair it
#   sudo pad-pair.sh AA:BB:...    pair this address
#   sudo pad-pair.sh --list       what is paired now
# The CodexPad-S10 does not pair this way: hold Start + Cross on it (s10-pad.service).
#
# The order follows the upstream daemon's (configd/src/bluez.rs): an LE pad (Xbox) is connected
# first, which bonds it, and paired only if that did not; a classic pad (BlueZ reports a Class) is
# paired first, then connected. Trusted in both cases, which is what makes it reconnect by itself.
set -u
say() { printf '%s\n' "$*"; }
die() { printf '错误：%s\n' "$*" >&2; exit 1; }
command -v bluetoothctl >/dev/null 2>&1 || die "没有 bluetoothctl（apt install bluez）"
[ "$(id -u)" = 0 ] || die "要 root：sudo $0"
systemctl start bluetooth 2>/dev/null || true
bt() { bluetoothctl "$@" 2>&1; }
field() { bt info "$1" | sed -n "s/^[[:space:]]*$2: //p" | head -n 1; }

if [ "${1:-}" = --list ]; then
    bt devices Paired 2>/dev/null || bt paired-devices
    exit 0
fi

bt power on >/dev/null
bt pairable on >/dev/null   # duck-ble closes pairing a few minutes after boot; a pad needs it open
looks_like_pad() { # <address>: a gamepad by BlueZ's icon, its LE appearance, its class, or its name
    info="$(bt info "$1")"
    name="$(printf '%s\n' "$info" | sed -n 's/^[[:space:]]*Name: //p' | head -n 1)"
    case "$name" in CodexPad-*) return 1 ;; esac
    printf '%s\n' "$info" | grep -qE 'Icon: input-gaming|Appearance: 0x03c4' && return 0
    cls="$(printf '%s\n' "$info" | sed -n 's/^[[:space:]]*Class: //p' | head -n 1)"
    if [ -n "$cls" ]; then
        c=$((cls)); [ $(((c >> 8) & 31)) = 5 ] && [ $(((c >> 2) & 15)) = 2 ] && return 0
    fi
    case "$name" in *Xbox*|*"Pro Controller"*|*DualSense*|*"Wireless Controller"*|*Gamepad*|*gamepad*) return 0 ;; esac
    return 1
}

if [ -n "${1:-}" ]; then
    addr="$(printf '%s' "$1" | tr a-f A-F)"
    say "扫描 15 秒，找 $addr……"
    bt --timeout 15 scan on >/dev/null
else
    say "扫描 15 秒：让手柄进入配对模式（Xbox：按顶部的小同步键直到灯快闪；Pro 手柄：按住同步键直到灯来回跑；DualSense：同时按住 Create 和 PS）"
    found="$(bt --timeout 15 scan on | sed -n 's/.*\[NEW\] Device \([0-9A-F:]\{17\}\).*/\1/p' | sort -u)"
    cands=""
    for a in $found; do
        [ "$(field "$a" Paired)" = yes ] && continue
        looks_like_pad "$a" && cands="$cands $a"
    done
    set -- $cands
    [ $# -ge 1 ] || die "没找到处于配对模式的手柄。确认手柄灯在快闪，再试一次"
    if [ $# -gt 1 ]; then
        for a in "$@"; do say "  $a  $(field "$a" Name)"; done
        die "找到不止一个手柄，指定地址再试：sudo $0 <地址>"
    fi
    addr="$1"
fi

name="$(field "$addr" Name)"
bt scan off >/dev/null
[ "$(field "$addr" Paired)" = yes ] && { say "先删掉旧的配对"; bt remove "$addr" >/dev/null; bt --timeout 8 scan on >/dev/null; bt scan off >/dev/null; }
if [ -n "$(field "$addr" Class)" ]; then
    say "经典蓝牙手柄 ${name:-$addr}：配对 → 连接 → 信任"
    bt pair "$addr" | tail -n 1
    bt trust "$addr" >/dev/null
    bt connect "$addr" | tail -n 1
else
    say "BLE 手柄 ${name:-$addr}：连接 → （需要时）配对 → 信任"
    bt connect "$addr" | tail -n 1
    i=0; while [ "$(field "$addr" Paired)" != yes ] && [ $i -lt 10 ]; do sleep 1; i=$((i + 1)); done
    [ "$(field "$addr" Paired)" = yes ] || bt pair "$addr" | tail -n 1
    bt trust "$addr" >/dev/null
fi
if [ "$(field "$addr" Paired)" = yes ] && [ "$(field "$addr" Trusted)" = yes ]; then
    say "已配对 ${name:-手柄} $addr，以后开机会自己连上。padd 正在用它驾驶。"
else
    die "没配上（Paired=$(field "$addr" Paired) Trusted=$(field "$addr" Trusted)）。让手柄重新进入配对模式再试"
fi
