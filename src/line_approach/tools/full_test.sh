#!/usr/bin/env bash
# Full missions with the real planner, traj_server, multipoint and px4ctrl nodes: takeoff, transit,
# approach, hover, retreat, return, landing. Use a ROS Noetic host with no flight interfaces.
# Usage: full_test.sh [FIRST_SEED [COUNT]]      default 601 20, camera on for even seeds
# ROS_TEST_RETRIGGERS=N lets the operator repeat a dropped leg up to N times. The default, 0, is the
# acceptance condition: nobody intervenes. ROS_TEST_STRAY=N sets the false lidar returns per frame,
# default 2 for this synthetic scenario.
# LINE_SIM_STEP_US sets wall pacing for each 5 ms physics step. Set 0 for a real-time stress run.
set -eo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
first=${1:-601} count=${2:-20}
if [[ ! $first =~ ^[1-9][0-9]*$ || ! $count =~ ^[1-9][0-9]*$ ]]; then
  echo "Expected a positive first seed and mission count." >&2
  exit 2
fi
export LINE_SIM_STEP_US=${LINE_SIM_STEP_US:-2500}
if [[ ! $LINE_SIM_STEP_US =~ ^(0|[1-9][0-9]*)$ ]]; then
  echo "LINE_SIM_STEP_US must be a nonnegative integer" >&2
  exit 2
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/line-full.XXXXXX")
echo "Artifacts: $work"
printf 'first=%s count=%s wall_us_per_5ms=%s jobs=%s retriggers=%s stray=%s\n' \
  "$first" "$count" "$LINE_SIM_STEP_US" "${ROS_TEST_JOBS:-1}" "${ROS_TEST_RETRIGGERS:-0}" "${ROS_TEST_STRAY:-2}" | tee "$work/run.txt"
mkdir -p "$work/src"
for dep in line_approach Utils/quadrotor_msgs Utils/uav_utils realflight_modules/px4ctrl user_command/multipoint \
           diff_planner/plan_manage diff_planner/plan_env diff_planner/path_searching \
           diff_planner/traj_opt diff_planner/traj_utils; do
  if [[ ! -f $pkg/../$dep/package.xml ]]; then
    echo "Missing src/$dep. Run: git submodule update --init src/realflight_modules/px4ctrl" >&2
    exit 1
  fi
  ln -s "$(cd "$pkg/../$dep" && pwd)" "$work/src/$(basename "$dep")"
done
# The upstream multipoint package does not declare its Eigen dependency.
export CPLUS_INCLUDE_PATH=/usr/include/eigen3${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}
cd "$work"
catkin_make -DCMAKE_BUILD_TYPE=Release -j"${BUILD_JOBS:-3}" > catkin.log 2>&1 || { tail -40 catkin.log; exit 1; }
source devel/setup.bash
missions=()
for ((seed = first; seed < first + count; ++seed)); do
  if ((seed % 2)); then vision=false; else vision=true; fi
  missions+=("full $seed $vision")
done
code=0
# Each mission has its own ROS master. Only tests/full_mission.launch reads LINE_SIM_STEP_US.
# Four concurrent missions produced control dropouts on the WSL test host.
ROS_TEST_JOBS=${ROS_TEST_JOBS:-1} "$pkg/tools/ros_test.sh" "$work/ros" "${missions[@]}" 2>&1 | tee ros.log || code=1
audit=()
if [[ $count == 20 && ${ROS_TEST_RETRIGGERS:-0} == 0 && ${ROS_TEST_STRAY:-2} == 2 ]]; then
  audit=(--campaign "$first")
else
  echo "Diagnostic run only. Stage 4 requires 20 consecutive missions, 0 retries, 2 stray returns."
fi
python3 "$pkg/tests/check_full.py" "${audit[@]}" --csv audit.csv "$work"/ros/full-*/ 2>&1 | tee audit.log || code=1
echo "Reports in $work"
exit $code
