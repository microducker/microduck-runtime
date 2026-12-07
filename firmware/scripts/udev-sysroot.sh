#!/usr/bin/env bash
# The one C library the board build links that zig does not supply: libudev, for padd's gilrs.
# Unpacks Debian 11's arm64 libudev (glibc 2.31, the floor `cargo board` targets; the robot loads
# its own newer libudev.so.1 at run time) into build/udev-sysroot, with a pkg-config stand-in
# that answers for that one module. Prints the environment to build with.
#   eval "$(scripts/udev-sysroot.sh)"
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SYS="$ROOT/build/udev-sysroot11"
LIB="$SYS/usr/lib/aarch64-linux-gnu"
if [ ! -e "$LIB/libudev.so.1.7.0" ]; then
    mkdir -p "$SYS/.deb"
    while read -r p sha; do
        f="$SYS/.deb/${p##*/}"
        curl -fsSL -o "$f" "http://deb.debian.org/debian/$p" >&2
        [ "$(shasum -a 256 "$f" | cut -d' ' -f1)" = "$sha" ] || { echo "hash mismatch: $f" >&2; exit 1; }
        x="$f.x"; mkdir -p "$x"
        (cd "$x" && ar x "$f" && tar -xf data.tar.* -C "$SYS")
    done <<'L'
pool/main/s/systemd/libudev-dev_247.3-7+deb11u5_arm64.deb 608eecca1c50230a5488ce436e30926f3b93c57ed018fd7318f1fd278070bdef
pool/main/s/systemd/libudev1_247.3-7+deb11u5_arm64.deb df88275dafcc3b0759ef03d5027fa1f90f48bf7aeec461887798bd18298fe799
L
fi
mkdir -p "$SYS/bin"
cat > "$SYS/bin/pkg-config" <<PC
#!/bin/sh
# pkg-config for libudev only (scripts/udev-sysroot.sh).
case " \$* " in *" libudev "*) ;; *) exit 1 ;; esac
case " \$* " in *--modversion*) echo 247; exit 0 ;; *--exists*) exit 0 ;; esac
out=""
case " \$* " in *--libs*) out="\$out -L$LIB -ludev" ;; esac
case " \$* " in *--cflags*) out="\$out -I$SYS/usr/include" ;; esac
echo \$out
PC
chmod +x "$SYS/bin/pkg-config"
echo "export PATH=\"$SYS/bin:\$PATH\" PKG_CONFIG_ALLOW_CROSS=1"
