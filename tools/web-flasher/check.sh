#!/bin/sh
# Environment check, pushed to the robot by the web workbench and run there before anything is
# installed:   sh /tmp/microduck-check.sh
# One line per item:  <ok|warn|fail|info>|<名称>|<详情>
# fail = install-on-robot.sh would refuse, or the workbench cannot work; warn = works, but look.
# The same requirements install-on-robot.sh checks, read-only: nothing here changes the robot.

say() { printf '%s|%s|%s\n' "$1" "$2" "$3"; }
have() { command -v "$1" >/dev/null 2>&1; }

# who runs our commands
if [ "$(id -u)" = 0 ]; then
    say ok "权限" "root"
elif have sudo && sudo -n true 2>/dev/null; then
    say ok "权限" "$(id -un)，可以免密 sudo"
else
    say fail "权限" "$(id -un) 不是 root，也不能免密 sudo：装不了固件"
fi

arch="$(uname -m)"
if [ "$arch" = aarch64 ]; then say ok "处理器架构" "$arch"
else say fail "处理器架构" "$arch：固件是 aarch64 的"; fi

if [ -d /run/systemd/system ]; then say ok "systemd" "$(systemctl --version 2>/dev/null | head -n 1)"
else say fail "systemd" "系统没有运行 systemd，robotd 的服务装不上"; fi

glibc="$(getconf GNU_LIBC_VERSION 2>/dev/null | awk '{print $2}')"
if [ -z "$glibc" ]; then
    say warn "glibc" "读不到版本，固件需要 2.31 或更新"
elif [ "$(printf '%s\n2.31\n' "$glibc" | sort -V | head -n 1)" = 2.31 ]; then
    say ok "glibc" "$glibc"
else
    say fail "glibc" "$glibc，比固件需要的 2.31 旧"
fi

missing=""
for t in tar gzip sha256sum install getent readlink systemd-sysusers; do have "$t" || missing="$missing $t"; done
if [ -z "$missing" ]; then say ok "系统工具" "tar、sha256sum 等都在"
else say fail "系统工具" "缺少:$missing"; fi

if have python3; then say ok "python3" "$(python3 --version 2>&1)"
else say fail "python3" "没有 python3：串口扫描、写入配置都要用它"; fi

# space: the package is ~15 MB, unpacked ~45 MB in /tmp; a release in /opt ~50 MB
free_mb() { df -Pm "$1" 2>/dev/null | awk 'NR==2 {print $4}'; }
for spec in "/tmp 100" "/opt 150"; do
    d="${spec% *}"; need="${spec#* }"
    [ -d "$d" ] || d=/
    f="$(free_mb "$d")"
    if [ -z "$f" ]; then say warn "空间 $d" "读不到"
    elif [ "$f" -ge "$need" ]; then say ok "空间 $d" "剩 ${f} MB"
    else say fail "空间 $d" "只剩 ${f} MB，至少要 ${need} MB"; fi
done

# an official installation is what install-on-robot.sh refuses to run over
ours() { [ -f "$1/.microduck-runtime" ] || [ -f "$1/.microduck-ds3566" ]; }
if [ -e /opt/robot/daemon/current ] || [ -L /opt/robot/daemon/current ]; then
    live="$(readlink -f /opt/robot/daemon/current 2>/dev/null)"
    if [ -n "$live" ] && ours "$live"; then say ok "已装固件" "${live##*/}"
    else say fail "已装固件" "${live:-/opt/robot/daemon/current} 不是本工具装的（像官方安装），要先手动卸掉"; fi
else
    say info "已装固件" "还没装过"
fi
for u in updaterd.service robot-boot-check.service robot-boot-check.timer; do
    f="/etc/systemd/system/$u"
    if [ -e "$f" ] && [ "$(readlink "$f" 2>/dev/null)" != /dev/null ]; then
        say fail "官方更新程序" "$u 存在，要先停掉并删除"
    fi
done
if [ -e /opt/robot/policies/current ]; then
    pl="$(readlink -f /opt/robot/policies/current 2>/dev/null)"
    if [ -n "$pl" ] && ours "$pl"; then say ok "模型集" "${pl##*/}"
    else say warn "模型集" "${pl##*/} 不是本工具装的（可能是官方 XL330 模型），安装会停下，需要手动处理"; fi
fi

if systemctl list-unit-files robotd.service >/dev/null 2>&1 && [ -f /etc/systemd/system/robotd.service ]; then
    st="$(systemctl is-active robotd 2>/dev/null)"
    if [ "$st" = active ]; then say ok "robotd" "在运行"
    else say warn "robotd" "${st:-未知}"; fi
fi

if [ -f /etc/robot/robotd.toml ]; then say info "配置文件" "已有 /etc/robot/robotd.toml（安装不会覆盖，只改串口）"
else say info "配置文件" "还没有，安装时新建"; fi

cal=/etc/robot/feetech-calibration.toml
if [ ! -f "$cal" ]; then say info "舵机标定" "还没有，安装时放 HD1910 标准标定"
elif grep -qE '^[[:space:]]*zero[[:space:]]*=' "$cal"; then say ok "舵机标定" "已有，安装不会改"
else say info "舵机标定" "只有格式示例（零位没填），安装时换成 HD1910 标准标定"; fi

ort=""
for dir in /usr/local/lib /usr/lib /usr/lib/aarch64-linux-gnu; do
    f="$(readlink -f "$dir/libonnxruntime.so.1" 2>/dev/null)" && [ -f "$f" ] && { ort="${f##*/libonnxruntime.so.}"; break; }
done
if [ -z "$ort" ]; then say info "ONNX Runtime" "没有，安装时装 1.28.0（跑模型要用）"
elif [ "$(printf '%s\n1.23\n' "$ort" | sort -V | head -n 1)" = 1.23 ]; then say ok "ONNX Runtime" "$ort"
else say info "ONNX Runtime" "$ort 太旧，安装时换成 1.28.0"; fi

# gamepads: standard pads pair through BlueZ; the CodexPad-S10 also needs /dev/uinput
if command -v bluetoothctl >/dev/null 2>&1; then
    bv="$(bluetoothctl --version 2>/dev/null | awk '{print $2}')"
    if [ "$(systemctl is-active bluetooth 2>/dev/null)" = active ]; then say ok "蓝牙" "BlueZ ${bv:-?}，在运行"
    else say warn "蓝牙" "BlueZ ${bv:-?} 没在运行：systemctl enable --now bluetooth，手柄才能连"; fi
    if [ -n "$bv" ] && [ "$(printf '%s\n5.55\n' "$bv" | sort -V | head -n 1)" != 5.55 ]; then
        say warn "蓝牙" "BlueZ $bv 比 S10 手柄要的 5.55 旧"
    fi
else
    say warn "蓝牙" "没有 BlueZ（apt install bluez）：手柄用不了，其余照常"
fi
if [ -e /dev/uinput ] || modinfo uinput >/dev/null 2>&1 || grep -qw uinput /lib/modules/"$(uname -r)"/modules.builtin 2>/dev/null; then
    say ok "虚拟手柄" "内核支持 uinput（S10 手柄要用）"
else
    say warn "虚拟手柄" "内核没有 uinput：S10 手柄用不了，官方手柄不受影响"
fi

for u in /etc/systemd/system/codexpad-s10.service /lib/systemd/system/codexpad-s10.service; do
    [ -e "$u" ] && say warn "旧的 S10 程序" "有 codexpad-s10.service（不是本工具装的），会和新的 s10-pad 抢同一个手柄：systemctl disable --now codexpad-s10"
done
if command -v nmcli >/dev/null 2>&1; then say ok "配网" "有 NetworkManager，手机能给机器人配 Wi-Fi"
else say warn "配网" "没有 NetworkManager（apt install network-manager）：手机能遥控，但配不了 Wi-Fi"; fi

year="$(date +%Y)"
if [ "$year" -ge 2025 ] 2>/dev/null; then say ok "系统时间" "$(date '+%F %T')"
else say warn "系统时间" "$(date '+%F %T')，时间不对，日志和备份文件名会乱"; fi
