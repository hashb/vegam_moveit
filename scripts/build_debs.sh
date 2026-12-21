#!/usr/bin/env bash
# Build ros-jazzy-vegam and ros-jazzy-vegam-moveit .debs locally on Ubuntu 24.04 (noble).
# Usage:
#   ./scripts/build_debs.sh                             # fetches vegam v0.0.3, outputs to ./debs
#   ./scripts/build_debs.sh ./my-debs                   # custom output directory
#   VEGAM_REF=main ./scripts/build_debs.sh              # use a different vegam tag or branch
#   VEGAM_SRC=../vegam ./scripts/build_debs.sh          # use a local checkout of vegam
#   ./scripts/build_debs.sh <vegam_dir> <moveit_dir> [out_dir]
# Tested 2026-12-17 with ROS 2 Jazzy, MoveIt 2.12.4, bloom 0.14.4.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
VEGAM_REPO=${VEGAM_REPO:-https://github.com/hashb/vegam.git}
VEGAM_REF=${VEGAM_REF:-v0.0.3}
VEGAM_SRC=${VEGAM_SRC:-}
MOVEIT_SRC=$REPO
OUT=$PWD/debs

if [ "$#" -ge 2 ]; then
  VEGAM_SRC=$(realpath "$1")
  MOVEIT_SRC=$(realpath "$2")
  OUT=$(realpath -m "${3:-$PWD/debs}")
elif [ "$#" -eq 1 ]; then
  if [ -d "$1/.git" ] && [ -f "$1/package.xml" ]; then
    VEGAM_SRC=$(realpath "$1")
  else
    OUT=$(realpath -m "$1")
  fi
fi

TMP_VEGAM=""
cleanup() {
  if [ -n "$TMP_VEGAM" ]; then
    rm -rf "$TMP_VEGAM"
  fi
}
trap cleanup EXIT

if [ -z "$VEGAM_SRC" ]; then
  TMP_VEGAM=$(mktemp -d)
  echo "Fetching vegam ($VEGAM_REF) from $VEGAM_REPO..."
  git clone --depth 1 --branch "$VEGAM_REF" "$VEGAM_REPO" "$TMP_VEGAM/vegam"
  VEGAM_SRC=$TMP_VEGAM/vegam
fi

export DEBIAN_FRONTEND=noninteractive ROS_DISTRO=jazzy

# 1. ROS apt repo + tools (skip if already set up)
if [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list
  sudo apt-get update
fi
sudo apt-get install -y python3-bloom python3-rosdep fakeroot debhelper dh-python build-essential
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init

# 2. Teach rosdep that the "vegam" key is our local deb (not in rosdistro yet)
sudo mkdir -p /etc/ros/rosdep/local
printf 'vegam:\n  ubuntu:\n    noble: [ros-jazzy-vegam]\n' | sudo tee /etc/ros/rosdep/local/vegam.yaml
echo "yaml file:///etc/ros/rosdep/local/vegam.yaml" | sudo tee /etc/ros/rosdep/sources.list.d/50-vegam.list
rosdep update --rosdistro jazzy

build() {  # $1 = source dir, $2 = package name
  rm -rf "$OUT/$2"; mkdir -p "$OUT"
  git -C "$1" archive --prefix="$2/" HEAD | tar -x -C "$OUT"
  (cd "$OUT/$2" && rosdep install --from-paths . --ignore-src -y --rosdistro jazzy \
     && bloom-generate rosdebian --os-name ubuntu --os-version noble --ros-distro jazzy \
     && DEB_BUILD_OPTIONS="nocheck parallel=$(nproc)" fakeroot debian/rules binary)
}

# 3. vegam first, install it, then vegam_moveit on top
build "$VEGAM_SRC" vegam
sudo apt-get install -y "$OUT"/ros-jazzy-vegam_*.deb
build "$MOVEIT_SRC" vegam_moveit
ls -1 "$OUT"/*.deb
