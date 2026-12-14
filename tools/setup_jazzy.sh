#!/usr/bin/env bash
# Bootstrap the official ROS apt source and install the Ubuntu 24.04 stack.
set -euo pipefail
. /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 24.04 ]]; then
  echo "Requires Ubuntu 24.04 (Noble)." >&2
  exit 1
fi
sudo -v
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
  sudo apt-get update
  sudo apt-get install -y curl software-properties-common
  sudo add-apt-repository -y -n universe
  source_release=https://github.com/ros-infrastructure/ros-apt-source/releases
  source_version=$(curl -fsSL -o /dev/null -w '%{url_effective}' "$source_release/latest")
  source_version=${source_version##*/}
  [[ "$source_version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]]
  download_dir=$(mktemp -d)
  trap 'rm -f -- "$download_dir/ros2-apt-source.deb"; rmdir -- "$download_dir"' EXIT
  curl -fsSL -o "$download_dir/ros2-apt-source.deb" \
    "$source_release/download/$source_version/ros2-apt-source_${source_version}.noble_all.deb"
  sudo dpkg -i "$download_dir/ros2-apt-source.deb"
fi
sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-rviz2 ros-dev-tools \
  build-essential cmake libeigen3-dev python3-matplotlib libgl1-mesa-dri libegl-mesa0
if [[ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update
cd "$(dirname "$0")/.."
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
