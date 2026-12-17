#!/usr/bin/env bash
# Record the RViz demo in Docker and write it into the Pages site (docs/media).
# Usage: demo/record.sh /path/to/vegam [out_dir]
#   /path/to/vegam is a git checkout of the C++ Vegam library (with package.xml).
# Needs only Docker; works on Apple Silicon and x86_64 hosts.
set -euo pipefail
VEGAM_SRC=$(cd "$1" && pwd)
REPO=$(cd "$(dirname "$0")/.." && pwd)
OUT=${2:-$REPO/docs/media}
CTX=$(mktemp -d)
trap 'rm -rf "$CTX"' EXIT

mkdir -p "$CTX/src/vegam" "$CTX/src/vegam_moveit" "$OUT"
git -C "$VEGAM_SRC" archive HEAD | tar -x -C "$CTX/src/vegam"
git -C "$REPO" ls-files -z --cached --others --exclude-standard \
  | grep -zv '^docs/' | (cd "$REPO" && xargs -0 tar -c) | tar -x -C "$CTX/src/vegam_moveit"
cp -R "$REPO/demo" "$CTX/demo"

docker build -f "$REPO/demo/Dockerfile" -t vegam-moveit-demo "$CTX"
RAW=$(mktemp -d)
# DEMO_MAX_JERK (default 50) and DEMO_SEED (default 7) pass through when set.
docker run --rm --network none -e DEMO_MAX_JERK -e DEMO_SEED -v "$RAW:/out" vegam-moveit-demo
docker run --rm -v "$RAW:/out" -v "$OUT:/site" vegam-moveit-demo /demo/finish.sh
echo "Wrote $(ls "$OUT" | tr "\n" " ")to $OUT"
