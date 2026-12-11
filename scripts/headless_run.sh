#!/usr/bin/env bash
# Headless end-to-end runs inside the container (no Gazebo GUI, no RViz), logs under
# ros2_ws/log/headless/<timestamp>_<mode>/:
#   scripts/headless_run.sh map      SLAM Toolbox + auto_mapper, then save_map.sh
#   scripts/headless_run.sh mission  Nav2 + AMCL on the saved map + mission, then the
#                                    ground-truth cube report (scripts/cube_report.py)
# Each run starts and ends by stopping every ROS 2 / Gazebo process in this container.
set -uo pipefail

MODE=${1:?usage: headless_run.sh map|mission}
LOG_DIR=/workspace/ros2_ws/log/headless/$(date +%Y%m%d_%H%M%S)_${MODE}
mkdir -p "${LOG_DIR}"

# ROS setup scripts read unset variables, so relax -u while sourcing them
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source /workspace/ros2_ws/install/setup.bash
set -u

# Nodes started by a killed `ros2 launch` outlive it (e.g. a second parameter_bridge doubling
# /tf and /scan), so match every ROS executable, not just the launchers
ROS_PROCS='ros2 (launch|run)|gz sim|/opt/ros/jazzy/lib/|/workspace/ros2_ws/install/'
stop_ros() {
  pkill -INT -f "${ROS_PROCS}" 2>/dev/null
  sleep 5
  pkill -9 -f "${ROS_PROCS}" 2>/dev/null
  # Shared-memory segments left by killed processes (ipc: host keeps them on the host) make
  # FastDDS drop service responses, e.g. Nav2's lifecycle bringup hangs
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
}
stop_ros

PIDS=()
start() {
  local name=$1
  shift
  "$@" > "${LOG_DIR}/${name}.log" 2>&1 &
  PIDS+=($!)
}
wait_for() {  # wait_for <log> <pattern> <timeout_s>
  local i
  for ((i = 0; i < $3; i += 2)); do
    grep -q "$2" "${LOG_DIR}/$1.log" 2>/dev/null && return 0
    sleep 2
  done
  return 1
}
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "${p}" 2>/dev/null; done
  sleep 10
  stop_ros
  echo "Logs: ${LOG_DIR}"
}
trap cleanup EXIT

start sim ros2 launch push_bot_gazebo sim.launch.py use_rviz:=false gz_gui:=false
sleep 20

if [ "${MODE}" = map ]; then
  start slam ros2 launch push_bot_navigation slam.launch.py use_rviz:=false
  sleep 10
  start auto_mapper ros2 run push_bot_mission auto_mapper
  if ! wait_for auto_mapper 'sweep COMPLETE' 2400; then
    echo 'auto_mapper did not finish in time'
    exit 1
  fi
  sleep 5
  echo 'Ground-truth robot pose at the end of mapping (route ends near (-2.40, -1.35)):'
  gz topic -e -n 1 -t /world/competition_arena/pose/info | grep -A12 'name: "push_bot"' | grep -A3 'position'
  /workspace/scripts/save_map.sh 2>&1 | tee "${LOG_DIR}/save_map.log"
else
  start nav ros2 launch push_bot_navigation navigation.launch.py use_rviz:=false
  if ! wait_for nav 'lifecycle_manager_navigation.*Managed nodes are active' 120; then
    echo 'Nav2 navigation stack did not become active'
    exit 1
  fi
  sleep 5
  start mission ros2 launch push_bot_mission mission.launch.py
  if ! wait_for mission 'MISSION_COMPLETE' 2400; then
    echo 'mission did not complete in time'
  fi
  sleep 2
  grep -E 'DELIVERED|NOT confirmed|RECOVER|MISSION_COMPLETE|Starting timed' "${LOG_DIR}/mission.log" \
    | tee "${LOG_DIR}/mission_summary.txt"
  python3 /workspace/scripts/cube_report.py | tee "${LOG_DIR}/cube_report.txt"
fi
