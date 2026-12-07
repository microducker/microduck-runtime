#!/bin/sh
# Pushed to the robot by the web flasher as /tmp/microduck-flash.sh and run there:
#   sh /tmp/microduck-flash.sh <sha256 of the package> <servo port> <apply profile: 1|0> [enable policies: 1|0]
# The package itself was pushed to /tmp/microduck-pkg.tar.gz just before.
set -eu
PKG=/tmp/microduck-pkg.tar.gz
DIR=/tmp/microduck-pkg
WANT="$1"; PORT="$2"; PROFILE="$3"; ENABLE="${4:-0}"; CHECK_FAIL=0

SUDO=""
if [ "$(id -u)" != 0 ]; then
    command -v sudo >/dev/null 2>&1 || { echo "不是 root，也没有 sudo，装不了"; exit 2; }
    SUDO="sudo -n"
fi

echo "== 校验安装包"
GOT="$(sha256sum "$PKG" | cut -d' ' -f1)"
[ "$GOT" = "$WANT" ] || { echo "机器人上的文件和电脑上的不一致：$GOT"; exit 3; }
echo "一致：$GOT"

echo "== 解压"
rm -rf "$DIR"; mkdir -p "$DIR"
tar -xmzf "$PKG" -C "$DIR" --warning=no-unknown-keyword 2>/dev/null || tar -xmzf "$PKG" -C "$DIR"
cd "$DIR"/*/
echo "$(pwd)"

echo "== 安装"
$SUDO ./install-on-robot.sh --port "$PORT"

# install-on-robot.sh only fills the port into a new config; on a robot that already has one, put
# the port chosen in the page into its [bus] section (backed up first) when it differs.
echo "== 舵机串口：$PORT"
$SUDO python3 - "$PORT" <<'EOF'
import os, re, shutil, sys, time
port, base, user = sys.argv[1], "/etc/robot/robotd.toml", "/var/lib/robot/robotd.toml"
def bus_port(text):
    section, found = None, None
    for line in text.splitlines():
        m = re.match(r"\s*\[([^\]]+)\]", line)
        if m: section = m.group(1).strip(); continue
        m = re.match(r'\s*port\s*=\s*"([^"]*)"', line)
        if m and section == "bus": found = m.group(1)
    return found
text = open(base).read()
if bus_port(text) == port:
    print("配置里已经是这个串口")
else:
    shutil.copy2(base, f"{base}.bak-{time.strftime('%Y%m%d-%H%M%S')}")
    out, section, done = [], None, False
    for line in text.splitlines():
        m = re.match(r"\s*\[([^\]]+)\]", line)
        if m: section = m.group(1).strip()
        elif section == "bus" and re.match(r"\s*port\s*=", line) and not done:
            line, done = f'port = "{port}"', True
        out.append(line)
    if not done:
        i = next((k for k, l in enumerate(out) if re.match(r"\s*\[bus\]", l)), None)
        if i is None: out += ["", "[bus]", f'port = "{port}"']
        else: out.insert(i + 1, f'port = "{port}"')
    open(base, "w").write("\n".join(out) + "\n")
    print(f"已写入 {base}（原文件已备份）")
if os.path.exists(user) and bus_port(open(user).read()) not in (None, port):
    print(f"注意：{user} 里的 [bus] port 会覆盖它，请手动改掉")
EOF

if [ "$PROFILE" = 1 ]; then
    if [ -x ./apply-hd1910-profile.sh ]; then
        if [ "$ENABLE" = 1 ]; then
            echo "== 写入 HD1910 实机参数、启用模型并核对"
            $SUDO ./apply-hd1910-profile.sh --enable-policies || CHECK_FAIL=1
        else
            echo "== 写入 HD1910 实机参数并核对"
            $SUDO ./apply-hd1910-profile.sh || CHECK_FAIL=1
        fi
    else
        echo "== 这个包没有 apply-hd1910-profile.sh，跳过配置"
    fi
fi

echo "== 启动"
$SUDO systemctl restart robotd
sleep 3
STATE="$(systemctl is-active robotd || true)"
echo "robotd: $STATE"
readlink /opt/robot/daemon/current || true
[ "$STATE" = active ]
rm -f "$PKG"
if [ "$CHECK_FAIL" = 1 ]; then
    echo "robotd 在运行，但实机参数没核对成功：看上面 NOT OK 或 cannot check yet 后面的说明"
    exit 4
fi
