#!/usr/bin/env bash
# From a sourced ROS Noetic shell. Only a temporary catkin workspace is built.
set -eo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/line-eval.XXXXXX")
echo "Artifacts: $work"
mkdir -p "$work/src"
ln -s "$pkg" "$work/src/line_approach"
# px4ctrl is the real flight controller node. It is only ever connected to the simulator.
for dep in Utils/quadrotor_msgs Utils/uav_utils realflight_modules/px4ctrl; do
  if [[ ! -f $pkg/../$dep/package.xml ]]; then
    echo "Missing src/$dep. Run: git submodule update --init src/realflight_modules/px4ctrl" >&2
    exit 1
  fi
  ln -s "$(cd "$pkg/../$dep" && pwd)" "$work/src/$(basename "$dep")"
done
jobs=$(( $(nproc) < 12 ? $(nproc) : 12 ))
cd "$work"
{
  grep PRETTY_NAME /etc/os-release
  grep -m1 'model name' /proc/cpuinfo || uname -m
  g++ --version | head -1
  pkg-config --modversion opencv4
  echo "ROS_DISTRO=$ROS_DISTRO"
  echo "catkin_make -DCMAKE_BUILD_TYPE=Release -j$jobs"
  catkin_make -DCMAKE_BUILD_TYPE=Release -j"$jobs"
} 2>&1 | tee catkin.log
# Only this package. The upstream uav_utils test is not built by catkin_make and lacks an include path.
(cd build/line_approach && ctest -V -j4 --output-on-failure) 2>&1 | tee tests.log
exe=$work/devel/lib/line_approach/line_eval
for mode in fusion lidar; do
  flags=()
  if [[ $mode == lidar ]]; then flags+=(--lidar-only); fi
  "$exe" --synthetic "${flags[@]}" --csv "$mode-frames.csv" > "$mode.csv" 2> "$mode-rss.log"
  cat "$mode.csv" "$mode-rss.log"
done
# Sparse tilted Mid-360 model. Exit code 2 means some distance is below 95 % recall.
sparse() {
  local out=$1 code=0
  shift
  "$exe" --synthetic --mid360 --lidar-only "$@" --csv "$out-frames.csv" > "$out.csv" 2> "$out-rss.log" || code=$?
  [[ $code == 0 || $code == 2 ]] || return "$code"
  { echo "== $out $* (exit $code)"; cat "$out.csv"; } > "$out.log"
}
# Six threads per run, at most two runs at a time.
sparse mid360 & a=$!
sparse mid360-heldout --first-seed 101 & b=$!
wait $a; wait $b
sparse mid360-single-scan --single-scan & a=$!
sparse mid360-level --tilt-deg 0 & b=$!
wait $a; wait $b
sparse mid360-12mm --wire-mm 12
cat mid360.log mid360-heldout.log mid360-single-scan.log mid360-level.log mid360-12mm.log | tee sparse.log
python3 "$pkg/tests/check_metrics.py" "$work" 2>&1 | tee independent.log
{
  python3 "$pkg/tools/make_smoke_bag.py" smoke.bag
  "$exe" --bag smoke.bag --config "$pkg/config/fixture.yaml" --csv replay.csv --imu-is-body
  "$exe" --bag smoke.bag --config "$pkg/config/fixture.yaml" --csv baseline.csv --lidar-only --imu-is-body
  python3 "$pkg/tests/check_replay.py" replay.csv baseline.csv
} 2>&1 | tee replay.log
# Closed-loop approach. Traces cover the first five seeds of every scenario.
sim=$work/devel/lib/line_approach/approach_sim
{
  "$sim" --csv approach-runs.csv --trace approach-trace.csv
  echo '== real detector in the loop'
  "$sim" --perception --csv approach-perception-runs.csv --trace approach-perception-trace.csv
  python3 "$pkg/tests/check_approach.py" approach-trace.csv approach-perception-trace.csv
} 2>&1 | tee approach.log
# Online nodes, in real time. Runs last so that nothing else loads the machine.
source "$work/devel/setup.bash"
"$pkg/tools/ros_test.sh" "$work/ros" 2>&1 | tee ros.log
echo "Reports in $work"
