#!/usr/bin/env bash
# Reproduce the MoveIt 2 TOTG vs vegam comparison benchmark inside Docker.
# Usage:
#   ./comparison/run.sh                      # fetches vegam v0.0.3 from GitHub
#   VEGAM_REF=main ./comparison/run.sh       # use a different tag or branch
#   VEGAM_SRC=../vegam ./comparison/run.sh   # use a local checkout of vegam
#   OMPL_SEED=42 ./comparison/run.sh         # override OMPL RNG seed
#   ./comparison/run.sh [local_vegam_dir] [out_dir]
set -euo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
VEGAM_REPO=${VEGAM_REPO:-https://github.com/hashb/vegam.git}
VEGAM_REF=${VEGAM_REF:-v0.0.3}
VEGAM_SRC=${1:-${VEGAM_SRC:-}}
OUT=${2:-${OUT_DIR:-$REPO/comparison/results}}
CTX=$(mktemp -d)
trap 'rm -rf "$CTX"' EXIT

mkdir -p "$CTX/src/vegam" "$CTX/src/vegam_moveit" "$CTX/src/vegam_moveit_comparison" "$CTX/comparison" "$OUT"

if [ -n "$VEGAM_SRC" ]; then
  VEGAM_SRC=$(cd "$VEGAM_SRC" && pwd)
  echo "Using local vegam checkout: $VEGAM_SRC"
  git -C "$VEGAM_SRC" archive HEAD | tar -x -C "$CTX/src/vegam"
else
  echo "Fetching vegam ($VEGAM_REF) from $VEGAM_REPO..."
  git clone --depth 1 --branch "$VEGAM_REF" "$VEGAM_REPO" "$CTX/vegam-clone"
  git -C "$CTX/vegam-clone" archive HEAD | tar -x -C "$CTX/src/vegam"
  rm -rf "$CTX/vegam-clone"
fi

# Copy vegam_moveit (excluding docs/ and comparison/).
git -C "$REPO" ls-files -z --cached --others --exclude-standard \
  | grep -zv '^docs/' \
  | grep -zv '^comparison/' \
  | (cd "$REPO" && xargs -0 tar -c) | tar -x -C "$CTX/src/vegam_moveit"

# Copy standalone benchmark package and Python scripts.
cp -R "$REPO/comparison/benchmark_pkg/." "$CTX/src/vegam_moveit_comparison/"
cp "$REPO/comparison/run_in_container.py" "$REPO/comparison/plot_results.py" "$CTX/comparison/"

docker build -f "$REPO/comparison/Dockerfile" -t vegam-moveit-comparison "$CTX"
docker run --rm --network none \
  -e OMPL_SEED="${OMPL_SEED:-42}" \
  -e SAMPLE_PERIOD="${SAMPLE_PERIOD:-0.004}" \
  -e BLEND_TOLERANCE="${BLEND_TOLERANCE:-0.01}" \
  -v "$OUT:/out" \
  vegam-moveit-comparison

echo "Results written to $OUT:"
ls -lh "$OUT"
