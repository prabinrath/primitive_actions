#!/bin/bash
# Headless demo: mock FR3 + upstream action servers + upstream test clients.
# Prints "[demo] RESULT: PASS|FAIL" (exit code 0/1).
set -eo pipefail
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source /ws/install/setup.bash

DEMO_OUT="${DEMO_OUT:-$(mktemp -d -t primitive_actions_demo.XXXXXX)}"
export DEMO_OUT
OPEN_LOOP="${DEMO_OPEN_LOOP:-true}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "[demo] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} open_loop=${OPEN_LOOP} logs in ${DEMO_OUT}"

PIDS=()
cleanup() {
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
    sleep 1
    for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null || true; done
}
trap cleanup EXIT

python3 "${HERE}/mock_fr3.py" > "${DEMO_OUT}/mock_fr3.log" 2>&1 &
PIDS+=($!)
# Same parameters as launch/primitive_actions.launch.py (robot-side nodes excluded).
ros2 run primitive_actions cartesian_path_action_server --ros-args \
    -p default_alpha:=0.95 -p position_threshold:=0.005 -p orientation_threshold:=0.02 \
    -p waypoint_timeout:=30.0 -p control_rate:=50.0 -p open_loop_max_vel:=0.5 \
    > "${DEMO_OUT}/cartesian_path_action_server.log" 2>&1 &
PIDS+=($!)
ros2 run primitive_actions primitive_action_planner --ros-args \
    -p approach_height:=0.10 -p cartesian_alpha:=0.95 -p interp_step:=0.005 \
    -p interp_step_rad:=0.02 -p gripper_open_width:=0.08 -p gripper_speed:=0.1 \
    -p gripper_force:=30.0 -p "open_loop:=${OPEN_LOOP}" \
    > "${DEMO_OUT}/primitive_action_planner.log" 2>&1 &
PIDS+=($!)

rc=0
python3 "${HERE}/demo_check.py" || rc=$?

echo "---- cartesian_path_action_server log (excerpt) ----"
grep -E "ready|Goal accepted|Open-loop|reached|Timeout|rror" \
    "${DEMO_OUT}/cartesian_path_action_server.log" | grep -v "Waypoint [0-9]*/" | head -40 || true
echo "---- primitive_action_planner log (excerpt) ----"
grep -vE "^\s*$" "${DEMO_OUT}/primitive_action_planner.log" | head -40 || true
exit "$rc"
