#!/usr/bin/env bash
# Record the RViz demo in Docker and write it into the Pages site (docs/media).
# Usage:
#   ./demo/record.sh                         # fetches vegam v0.0.3 from GitHub
#   VEGAM_REF=main ./demo/record.sh          # use a different tag or branch
#   VEGAM_SRC=../vegam ./demo/record.sh      # use a local checkout of vegam
#   ./demo/record.sh [local_vegam_dir] [out_dir]
# Needs only Docker and git; works on Apple Silicon and x86_64 hosts.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
VEGAM_REPO=${VEGAM_REPO:-https://github.com/hashb/vegam.git}
VEGAM_REF=${VEGAM_REF:-v0.0.3}
VEGAM_SRC=${1:-${VEGAM_SRC:-}}
OUT=${2:-${OUT_DIR:-$REPO/docs/media}}
CTX=$(mktemp -d)
trap 'rm -rf "$CTX"' EXIT

mkdir -p "$CTX/src/vegam" "$CTX/src/vegam_moveit" "$OUT"
if [ -n "$VEGAM_SRC" ]; then
  VEGAM_SRC=$(cd "$VEGAM_SRC" && pwd)
  git -C "$VEGAM_SRC" archive HEAD | tar -x -C "$CTX/src/vegam"
else
  echo "Fetching vegam ($VEGAM_REF) from $VEGAM_REPO..."
  git clone --depth 1 --branch "$VEGAM_REF" "$VEGAM_REPO" "$CTX/vegam-clone"
  git -C "$CTX/vegam-clone" archive HEAD | tar -x -C "$CTX/src/vegam"
  rm -rf "$CTX/vegam-clone"
fi
git -C "$REPO" ls-files -z --cached --others --exclude-standard \
  | grep -zv '^docs/' | (cd "$REPO" && xargs -0 tar -c) | tar -x -C "$CTX/src/vegam_moveit"
cp -R "$REPO/demo" "$CTX/demo"

docker build -f "$REPO/demo/Dockerfile" -t vegam-moveit-demo "$CTX"
RAW=$(mktemp -d)
# DEMO_MAX_JERK (default 50) and DEMO_SEED (default 7) pass through when set.
docker run --rm --network none -e DEMO_MAX_JERK -e DEMO_SEED -v "$RAW:/out" vegam-moveit-demo
docker run --rm -v "$RAW:/out" -v "$OUT:/site" vegam-moveit-demo /demo/finish.sh
echo "Wrote $(ls "$OUT" | tr "\n" " ")to $OUT"
