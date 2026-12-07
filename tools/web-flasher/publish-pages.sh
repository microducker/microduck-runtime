#!/bin/sh
# Publish the flasher and firmware packages to GitHub Pages (branch gh-pages, replaced each time,
# so the repository does not keep every old package):
#
#   tools/web-flasher/publish-pages.sh                    # the newest clean HD1910 package in firmware/build/dist
#   tools/web-flasher/publish-pages.sh a.tar.gz b.tar.gz  # these packages, the first one is "latest"
#
# The site is https://<owner>.github.io/<repo>/ ; the page lists releases.json, as with serve.sh.
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
REMOTE="${REMOTE:-origin}"

if [ $# -eq 0 ]; then
    latest="$(ls -t "$ROOT"/firmware/build/dist/microduck-runtime-*-hd1910-m835-*.tar.gz 2>/dev/null | grep -v '\.dirty-' | head -1 || true)"
    [ -n "$latest" ] || { echo "firmware/build/dist 里没有 HD1910 固件包：先运行 firmware/scripts/package.sh" >&2; exit 1; }
    set -- "$latest"
fi
for p in "$@"; do
    case "$(basename "$p")" in *.dirty-*) echo "不发布 .dirty 包（有未提交改动时打的）：$p" >&2; exit 1 ;; esac
    [ -f "$p" ] || { echo "没有这个文件：$p" >&2; exit 1; }
done

SITE="$(mktemp -d)"
trap 'rm -rf "$SITE"' EXIT
cp "$HERE/index.html" "$HERE/flash.sh" "$HERE/probe.py" "$HERE/check.sh" "$SITE/"
mkdir -p "$SITE/vendor" "$SITE/releases"
cp "$HERE"/vendor/* "$SITE/vendor/"
touch "$SITE/.nojekyll"
for p in "$@"; do cp "$p" "$SITE/releases/"; done

# Same format as serve.sh; the order given is the order shown, the first is "latest".
python3 - "$SITE" "$@" <<'EOF'
import hashlib, json, os, sys
site, pkgs = sys.argv[1], sys.argv[2:]
out = [{"file": os.path.basename(p), "size": os.path.getsize(p), "mtime": int(os.path.getmtime(p)),
        "sha256": hashlib.sha256(open(p, "rb").read()).hexdigest()} for p in pkgs]
json.dump(out, open(os.path.join(site, "releases.json"), "w"), ensure_ascii=False, indent=1)
for r in out:
    print(f"  {r['file']}  {r['sha256']}")
EOF

URL="$(git -C "$ROOT" remote get-url "$REMOTE")"
SRC="$(git -C "$ROOT" rev-parse --short HEAD)"
git -C "$SITE" init -q -b gh-pages
git -C "$SITE" add -A
git -C "$SITE" -c user.name="$(git -C "$ROOT" config user.name)" -c user.email="$(git -C "$ROOT" config user.email)" \
    commit -q -m "Web flasher and firmware packages (from $SRC)"
git -C "$SITE" push -q --force "$URL" gh-pages
echo "已发布到 $URL 的 gh-pages 分支"
