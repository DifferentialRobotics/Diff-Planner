#!/usr/bin/env bash
# From a sourced ROS Noetic shell. Only a temporary catkin workspace is built.
set -eo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/line-eval.XXXXXX")
echo "Artifacts: $work"
mkdir -p "$work/src"
ln -s "$pkg" "$work/src/line_approach"
cd "$work"
{
  grep PRETTY_NAME /etc/os-release
  grep -m1 'model name' /proc/cpuinfo || uname -m
  g++ --version | head -1
  pkg-config --modversion opencv4
  echo "ROS_DISTRO=$ROS_DISTRO"
  echo 'catkin_make -DCMAKE_BUILD_TYPE=Release -j4'
  catkin_make -DCMAKE_BUILD_TYPE=Release -j4
} 2>&1 | tee catkin.log
(cd build && ctest -V --output-on-failure) 2>&1 | tee tests.log
exe=$work/devel/lib/line_approach/line_eval
for mode in fusion lidar; do
  flags=()
  if [[ $mode == lidar ]]; then flags+=(--lidar-only); fi
  "$exe" --synthetic "${flags[@]}" --csv "$mode-frames.csv" > "$mode.csv" 2> "$mode-rss.log"
  cat "$mode.csv" "$mode-rss.log"
done
python3 "$pkg/tests/check_metrics.py" "$work" 2>&1 | tee independent.log
{
  python3 "$pkg/tools/make_smoke_bag.py" smoke.bag
  "$exe" --bag smoke.bag --config "$pkg/config/fixture.yaml" --csv replay.csv
  "$exe" --bag smoke.bag --config "$pkg/config/fixture.yaml" --csv baseline.csv --lidar-only
  python3 "$pkg/tests/check_replay.py" replay.csv baseline.csv
} 2>&1 | tee replay.log
echo "Reports in $work"
