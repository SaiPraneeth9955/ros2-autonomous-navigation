#!/usr/bin/env bash
# Keep colcon output on the Linux filesystem even if the checkout is on /mnt/c.
set -eo pipefail
source_dir=$(cd -- "$(dirname -- "$0")/.." && pwd)
build_root=${1:-"${XDG_CACHE_HOME:-$HOME/.cache}/ros2-autonomous-navigation/jazzy"}
source /opt/ros/jazzy/setup.bash
mkdir -p -- "$build_root"
cd -- "$build_root"
colcon --log-base log build --base-paths "$source_dir/src" --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon --log-base log test --base-paths "$source_dir/src" --event-handlers console_direct+
colcon test-result --verbose
ctest --test-dir build/mobile_navigation --output-on-failure -V
python3 -m unittest discover -s "$source_dir/tools" -v
python3 "$source_dir/tools/check_model.py"
printf 'Workspace overlay: %s/install/setup.bash\n' "$PWD"
