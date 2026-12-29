#!/usr/bin/env bash
# Online checks in a sourced workspace: a bag replay through the detector node, and closed-loop
# missions with the real px4ctrl node. Full missions can also use a fixed simulation time step.
# Usage: ros_test.sh OUTDIR ["scenario seed vision" ...]
set -eo pipefail
pkg=$(cd "$(dirname "$0")/.." && pwd)
out=$(mkdir -p "$1" && cd "$1" && pwd); shift
missions=("$@")
if [[ ${#missions[@]} == 0 ]]; then
  missions=("nominal 1 false" "nominal 2 true" "live_planner 3 false" "far_planner 4 false"
            "takeover_command 5 false" "takeover_mode 6 false" "rc_lost 7 false" "wire_lost 8 false"
            "cloud_stopped 9 false" "odometry_lost 10 false" "approach_killed 11 false"
            "detector_killed 12 false" "refuse_start 13 false" "clock_back 14 false")
fi

# launch PORT DIR STARTED_FILE ARGS... : its own master on the loopback, unreachable from any robot.
# The master starts first because roslaunch probes for one, and WSL lets a connection to a closed
# port of 127.0.0.1 hang for two minutes. roslaunch itself can fail to start. Only then, before
# STARTED_FILE exists, is it tried again.
launch() {
  local port=$1 dir=$2 started=$3 try master
  shift 3
  export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:$port ROS_LOG_DIR=$dir/log
  rosmaster --core -p "$port" > "$dir/master.log" 2>&1 < /dev/null & master=$!
  for try in {1..60}; do
    timeout 0.5 bash -c "exec 3<>/dev/tcp/127.0.0.1/$port" 2> /dev/null && break
    sleep 0.5
  done
  for try in 1 2 3; do
    timeout "${LAUNCH_TIMEOUT:-220}" roslaunch "$@" < /dev/null > "$dir/console-$try.log" 2>&1 || true
    [[ -e $started ]] && break
    echo "roslaunch did not start $(basename "$dir"), attempt $try" | tee -a "$out/relaunch.log"
  done
  kill "$master"
  wait "$master" || true
}
fly() {
  local port=$1 scenario=$2 seed=$3 vision=$4 dir=$out/$2-$3-$4 file=ros_sim.launch
  # The full mission also needs the planner packages in the workspace, see full_test.sh.
  if [[ $scenario == full ]]; then file=full_mission.launch; LAUNCH_TIMEOUT=420; fi
  mkdir -p "$dir/log"
  cp "$pkg/config/approach.yaml" "$dir/approach.yaml"
  rosrun line_approach ros_sim config "$dir" "$seed"
  launch "$port" "$dir" "$dir/trace.csv" "$pkg/tests/$file" dir:="$dir" \
    $([[ $scenario == full ]] || echo "scenario:=$scenario") seed:="$seed" vision:="$vision"
  [[ -s $dir/result.csv ]] || echo "$scenario,$seed,$vision,0,no result" > "$dir/result.csv"
}
replay() {
  local dir=$out/replay
  mkdir -p "$dir/log"
  python3 "$pkg/tools/make_smoke_bag.py" "$dir/smoke.bag"
  rosrun line_approach line_eval --bag "$dir/smoke.bag" --config "$pkg/config/fixture.yaml" \
    --csv "$dir/offline.csv" --imu-is-body > /dev/null
  launch 11410 "$dir" "$dir/online.log" "$pkg/tests/ros_replay.launch" bag:="$dir/smoke.bag" \
    offline:="$dir/offline.csv" result:="$dir/online.log"
}

full=
if [[ ${missions[0]} == full* ]]; then
  full=,climb_mps,final_climb_mps,first_speed_mps,first_yaw_rad,transit_jump_m,transit_yaw_step_rad,standby_m,home_m,trunk_m,touchdown_mps,duration_s,retriggers,stray
fi
# Keep the short bag replay separate from launching the heavier planner jobs.
# Its detector uses real monotonic time, including the 60 ms image wait.
replay
i=0
for m in "${missions[@]}"; do
  read -r scenario seed vision <<< "$m"
  while (( $(jobs -rp | wc -l) >= ${ROS_TEST_JOBS:-7} )); do wait -n || true; done
  fly $((11411 + i)) "$scenario" "$seed" "$vision" &
  i=$((i + 1))
done
wait
echo "scenario,seed,vision,pass,failure,reason,phases,min_gap_m,min_cmd_gap_m,hover_lateral_m,hover_gap_m,jump_p_m,jump_v_mps,jump_yaw_rad,first_offset_m,takeover_react_s,longest_cmd_interval_s,longest_sighting_interval_s,max_latency_s,max_core_ms,unconfirmed$full" > "$out/results.csv"
cat "$out"/*/result.csv >> "$out/results.csv"
cat "$out/results.csv"
passed=$(cut -d, -f4 "$out"/*/result.csv | grep -c '^1$' || true)
echo "ROS missions: $passed/${#missions[@]} pass"
cat "$out/replay/online.log" || true
grep -q '^PASS' "$out/replay/online.log" && [[ $passed == "${#missions[@]}" ]]
