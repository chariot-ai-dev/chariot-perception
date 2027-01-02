#!/usr/bin/env bash
# gen_code.sh: the code artheia generates from system/*/package.art (camingest/lib, meteor/lib, sim/lib, groundmap/lib, proto/).
#   tools/gen_code.sh <chariot-contracts checkout> [--check]
# The generated files are tracked: consumers fetch this repository at a commit and cannot run code generation.
# --check: regenerate in a clean export of HEAD and compare (CI). Needs `artheia` on the PATH (ARTHEIA overrides it).
# The imported packages (system.contracts, system.spr, system.drive) are links into the contracts checkout, for this step only.
set -euo pipefail
[ $# -ge 1 ] || { sed -n 2,7p "$0"; exit 2; }
CONTRACTS="$(cd "$1" && pwd)"; CHECK="${2:-}"
PKG="$(cd "$(dirname "$0")/.." && pwd)"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
if [ "$CHECK" = --check ]; then git -C "$PKG" archive HEAD | tar -x -C "$T"; else (cd "$PKG" && tar -c --exclude=./.git --exclude='./bazel-*' .) | tar -x -C "$T"; fi
rm -rf "$T/proto" "$T/system/contracts" "$T/system/spr" "$T/system/drive"
ln -s "$CONTRACTS/system/contracts" "$T/system/contracts"
ln -s "$CONTRACTS/system/spr" "$T/system/spr"
ln -s "$CONTRACTS/system/drive" "$T/system/drive"
for x in camingest:camingest meteor:meteor spr_scene:sim groundmap:groundmap; do
    fc="${x%%:*}"; out="${x##*:}"
    [ -d "$T/system/$fc" ] || continue
    rm -rf "$T/$out/lib"
    # the generator writes workspace-relative labels, so it runs in the root
    (cd "$T" && ${ARTHEIA:-artheia} gen-fc-lib "system/$fc/package.art" --out "$out" --proto-out proto --ns "ara::$fc")
    if [ "$CHECK" = --check ]; then diff -r "$T/$out/lib" "$PKG/$out/lib"
    else rm -rf "$PKG/$out/lib"; cp -r "$T/$out/lib" "$PKG/$out/lib"; fi
    if [ "$CHECK" = --check ]; then diff -r "$T/proto/system/$fc" "$PKG/proto/system/$fc"
    else rm -rf "$PKG/proto/system/$fc"; mkdir -p "$PKG/proto/system"; cp -r "$T/proto/system/$fc" "$PKG/proto/system/$fc"; fi
done
[ "$CHECK" != --check ] || echo "generated code is current"
