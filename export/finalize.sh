#!/usr/bin/env bash
# Verifies and seals a package written by `pixi run export-scene`, outside the simulator
# (plain usd-core, files read from disk): source physics fingerprint, validation, checksums.
#   bash export/finalize.sh <bio_demo root> <package dir>
set -euo pipefail
root=$1; pkg=$(cd "$2" && pwd)
src="$root/../../../Scene/scene_with_robot.usd"
run() { pixi run --manifest-path "$root/export/pixi.toml" python "$@"; }
run "$pkg/tools/fingerprint.py" "$src" "$pkg/physics_fingerprint.json"
run "$pkg/tools/validate.py" "$pkg" | tee "$pkg/VERIFIED.txt"
grep -qx OK "$pkg/VERIFIED.txt"
rm -rf "$pkg/tools/__pycache__" "$pkg/export_status.json"
(cd "$pkg" && find . -type f ! -name MANIFEST.sha256 -print0 | sort -z | xargs -0 sha256sum > MANIFEST.sha256)
echo "sealed: $pkg"
