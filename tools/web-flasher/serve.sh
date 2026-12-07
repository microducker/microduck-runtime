#!/bin/sh
# Serve the flasher on http://127.0.0.1:8765 (WebUSB needs localhost or https; file:// does not work).
# The page offers the packages firmware/scripts/package.sh left in firmware/build/dist, newest first:
# this links that directory as releases/ and lists it in releases.json (both git-ignored).
set -eu
cd "$(dirname "$0")"
DIST="${DIST:-../../firmware/build/dist}"
if [ -d "$DIST" ]; then
    ln -sfn "$DIST" releases
else
    rm -f releases
    echo "没有 $DIST：页面里只能手动选文件（先运行 firmware/scripts/package.sh）"
fi
python3 - <<'EOF'
import hashlib, json, os
d = "releases"
out = []
if os.path.isdir(d):
    for f in os.listdir(d):
        if f.startswith("microduck-runtime-") and f.endswith(".tar.gz"):
            p = os.path.join(d, f)
            out.append({"file": f, "size": os.path.getsize(p), "mtime": int(os.path.getmtime(p)),
                        "sha256": hashlib.sha256(open(p, "rb").read()).hexdigest()})
out.sort(key=lambda r: r["mtime"], reverse=True)
json.dump(out[:10], open("releases.json", "w"), ensure_ascii=False, indent=1)
print(f"固件包 {len(out)} 个，最新：{out[0]['file'] if out else '无'}")
EOF
echo "打开 http://127.0.0.1:8765 （Chrome / Edge）"
exec python3 -m http.server 8765 --bind 127.0.0.1
