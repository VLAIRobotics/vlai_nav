#!/usr/bin/env bash
# Build on the target Ubuntu 22.04 / ROS 2 Humble machine, without old overlays.
set -euo pipefail
SOURCE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: bash tool/build_workspace.sh [--dry-run] [colcon selection arguments...]'
  echo 'Single compiler, sequential packages, 3500 MiB cgroup memory limit, no build swap.'
  echo 'Stop navigation and the vehicle before building. No network/CAN settings are changed.'
  exit 0
fi
preview=false
if [[ "${1:-}" == --dry-run ]]; then preview=true; shift; fi
build_command=(colcon build --base-paths src --executor sequential --symlink-install
  --allow-overriding nav2_theta_star_planner
  --cmake-args -DRMW_IMPLEMENTATION=rmw_fastrtps_cpp -DBUILD_TESTING=OFF
  '-DCMAKE_CXX_FLAGS=--param=ggc-min-expand=10 --param=ggc-min-heapsize=32768')
build_command+=("$@")
if [[ "$preview" == true ]]; then
  printf 'Working directory: %s\n' "$SOURCE_ROOT"
  printf '%s\n' "MAKEFLAGS='-j1 -l1' CMAKE_BUILD_PARALLEL_LEVEL=1"
  printf '%q ' systemd-run --user --scope -p MemoryMax=3500M -p MemorySwapMax=0 nice -n 10 "${build_command[@]}"
  printf '\n'
  exit 0
fi
for process in chassis_driver fastlio_mapping fastdem_node; do
  if pgrep -x "$process" >/dev/null; then
    echo "Stop navigation and confirm the vehicle is stationary before building: $process is running." >&2
    exit 1
  fi
done
[[ -r /opt/ros/humble/setup.bash ]] || { echo 'Install ROS 2 Humble first.' >&2; exit 1; }
command -v systemd-run >/dev/null || { echo 'systemd-run is required for the build memory limit.' >&2; exit 1; }
systemctl --user show-environment >/dev/null 2>&1 || { echo 'A user systemd manager is required for the memory limit; build from a local/login user session.' >&2; exit 1; }
cd "$SOURCE_ROOT"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
set +u
source /opt/ros/humble/setup.bash
set -u
export MAKEFLAGS='-j1 -l1'
export CMAKE_BUILD_PARALLEL_LEVEL=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
systemd-run --user --scope -p MemoryMax=3500M -p MemorySwapMax=0 nice -n 10 "${build_command[@]}"
