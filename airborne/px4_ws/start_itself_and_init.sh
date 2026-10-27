#!/usr/bin/env bash
set -eo pipefail

WS=/workspace/px4_ws
PX4_WS=/home/planck/px4_Offboard
LOG_ROOT="$WS/log"
DDS_AGENT_DELAY_S=80
SCRIPT_STARTED_AT=$SECONDS

export LANG=${LANG:-zh_CN.UTF-8}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export RCUTILS_COLORIZED_OUTPUT=${RCUTILS_COLORIZED_OUTPUT:-1}

source /opt/ros/humble/setup.bash
source "$PX4_WS/install/setup.bash"
source "$PX4_WS/install/awaker_faster_lio_ros2/setup.bash"
source "$WS/install/setup.bash"

log_dir="$LOG_ROOT/car_state_track_car_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$log_dir" "$log_dir/ros"
export ROS_LOG_DIR="$log_dir/ros"

agent_pid=""; livox_pid=""; fastlio_pid=""; odom_pid=""; tracker_pid=""
cleanup() {
  set +e
  for pid in $tracker_pid $odom_pid $fastlio_pid $livox_pid $agent_pid; do [ -n "$pid" ] && kill -TERM "$pid" 2>/dev/null || true; done
  sleep 1
  for pid in $tracker_pid $odom_pid $fastlio_pid $livox_pid $agent_pid; do [ -n "$pid" ] && kill -KILL "$pid" 2>/dev/null || true; done
}
trap cleanup INT TERM EXIT

publish_startup_state() {
  local message="$1"
  echo "[startup] $message"
  ros2 topic pub --once --qos-reliability reliable --qos-durability volatile /Drone/state std_msgs/msg/String "{data: '$message'}" >/dev/null 2>&1 || true
}

wait_for_topic() {
  local topic="$1" label="$2" timeout_s="${3:-20}" elapsed=0
  publish_startup_state "Waiting for $label"
  while [ "$elapsed" -lt "$timeout_s" ]; do
    if timeout 2s ros2 topic echo --once "$topic" >/dev/null 2>&1; then publish_startup_state "$label ready"; return 0; fi
    sleep 1; elapsed=$((elapsed + 1))
  done
  publish_startup_state "Timeout waiting for $label"; return 1
}
require_running() { kill -0 "$1" 2>/dev/null || { publish_startup_state "$2 exited"; return 1; }; }

stop_existing_stack() {
  local pattern='[M]icroXRCEAgent udp4 -p 8888|[o]ffboard_grid_path|[c]ar_state_takeoff/lib|[c]ar_state_track_car/lib|[f]astlio_px4_odom_bridge|[f]asterlio_mapping|[l]ivox_ros_driver2_node'
  local pids remaining attempt
  pids="$(pgrep -f "$pattern" || true)"
  [ -z "$pids" ] && return 0
  echo "[info] stopping existing PX4/LIO stack: $pids"
  kill -TERM $pids 2>/dev/null || true
  for attempt in 1 2 3 4 5; do
    sleep 1
    remaining="$(pgrep -f "$pattern" || true)"
    [ -z "$remaining" ] && return 0
  done
  echo "[warn] force stopping stale PX4/LIO stack: $remaining"
  kill -KILL $remaining 2>/dev/null || true
  sleep 1
  remaining="$(pgrep -f "$pattern" || true)"
  [ -z "$remaining" ] || { echo "[error] stale PX4/LIO processes remain: $remaining"; return 1; }
}

stop_existing_stack || exit 1

delay_remaining=$((DDS_AGENT_DELAY_S - (SECONDS - SCRIPT_STARTED_AT)))
if [ "$delay_remaining" -gt 0 ]; then
  echo "[info] delaying Micro XRCE-DDS Agent until ${DDS_AGENT_DELAY_S}s after script start (${delay_remaining}s remaining)"
  sleep "$delay_remaining"
fi
publish_startup_state "Starting Micro XRCE-DDS Agent"
stdbuf -oL -eL MicroXRCEAgent udp4 -p 8888 >"$log_dir/microxrce_agent.log" 2>&1 & agent_pid=$!
sleep 1; require_running "$agent_pid" "Micro XRCE-DDS Agent" || exit 1
publish_startup_state "Starting Livox driver"
stdbuf -oL -eL ros2 launch livox_ros_driver2 msg_MID360_launch.py >"$log_dir/livox.log" 2>&1 & livox_pid=$!
wait_for_topic /livox/lidar "Livox lidar data" 25 || exit 1
require_running "$livox_pid" "Livox driver" || exit 1
publish_startup_state "Starting Faster-LIO"
stdbuf -oL -eL ros2 launch faster_lio_ros2 mapping.launch.py >"$log_dir/fasterlio.log" 2>&1 & fastlio_pid=$!
wait_for_topic /Odometry "Faster-LIO odometry" 30 || exit 1
require_running "$fastlio_pid" "Faster-LIO" || exit 1
publish_startup_state "Starting Fast-LIO to PX4 bridge"
stdbuf -oL -eL ros2 run px4_Offboard fastlio_px4_odom_bridge >"$log_dir/fastlio_px4_odom_bridge.log" 2>&1 & odom_pid=$!
wait_for_topic /fmu/out/vehicle_odometry "PX4 fused odometry" 15 || exit 1
require_running "$odom_pid" "Fast-LIO to PX4 bridge" || exit 1
publish_startup_state "Starting unified mission controller"
stdbuf -oL -eL ros2 run car_state_track_car car_state_track_car --task-one-config "$WS/src/car_state_track_car/config/track_car.yaml" --task-two-config "$WS/src/car_state_track_car/config/land_on_car.yaml" --skip-status-check >"$log_dir/car_state_missions.log" 2>&1 & tracker_pid=$!
sleep 1; require_running "$tracker_pid" "unified mission controller" || exit 1

publish_startup_state "All startup nodes ready"
echo "[info] nodes are running; publishing Init OK!"
ros2 topic pub --once --qos-reliability reliable --qos-durability volatile /Drone/state std_msgs/msg/String "{data: 'Init OK!'}" >/dev/null || {
  echo "[error] Init OK! publication failed"
  exit 1
}
echo "[ready] Task One: ros2 topic pub --once /car/state std_msgs/msg/String \"{data: 'Set off for Task One'}\""
echo "[ready] Task Two: ros2 topic pub --once /car/state std_msgs/msg/String \"{data: 'Set off for Task Two'}\""
echo "[ready] MaixCam2 topic: /Maixcam2/platform (geometry_msgs/msg/Point, pixel offsets)."
echo "[ready] /Drone/state reports protocol terminal states, tracking, landing, and disarm."
echo "[logs] $log_dir"
while true; do
  require_running "$agent_pid" "Micro XRCE-DDS Agent" || exit 1
  require_running "$livox_pid" "Livox driver" || exit 1
  require_running "$fastlio_pid" "Faster-LIO" || exit 1
  require_running "$odom_pid" "Fast-LIO to PX4 bridge" || exit 1
  require_running "$tracker_pid" "car tracking controller" || exit 1
  sleep 2
done
