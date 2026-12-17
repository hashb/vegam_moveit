#!/usr/bin/env bash
# Build ros-jazzy-vegam and ros-jazzy-vegam-moveit .debs locally on Ubuntu 24.04 (noble).
# Usage: build_debs.sh /path/to/vegam /path/to/vegam_moveit [out_dir]
# Tested 2026-12-17 with ROS 2 Jazzy, MoveIt 2.12.4, bloom 0.14.4.
set -euo pipefail
VEGAM_SRC=$(realpath "$1"); MOVEIT_SRC=$(realpath "$2"); OUT=$(realpath -m "${3:-$PWD/debs}")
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
