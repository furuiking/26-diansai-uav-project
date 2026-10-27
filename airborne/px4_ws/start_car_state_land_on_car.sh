#!/usr/bin/env bash
set -eo pipefail
WS=/workspace/px4_ws
PX4_WS=/home/planck/px4_Offboard
LOG_ROOT="$WS/log"
export LANG=${LANG:-zh_CN.UTF-8}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
export RCUTILS_COLORIZED_OUTPUT=${RCUTILS_COLORIZED_OUTPUT:-1}
source /opt/ros/humble/setup.bash
source "$PX4_WS/install/setup.bash"
source "$PX4_WS/install/awaker_faster_lio_ros2/setup.bash"
source "$WS/install/setup.bash"
log_dir="$LOG_ROOT/car_state_land_on_car_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$log_dir/ros"
export ROS_LOG_DIR="$log_dir/ros"
agent_pid=""; livox_pid=""; fastlio_pid=""; odom_pid=""; controller_pid=""
cleanup() {
  set +e
  for pid in $controller_pid $odom_pid $fastlio_pid $livox_pid $agent_pid; do [ -n "$pid" ] && kill -TERM "$pid" 2>/dev/null || true; done
  sleep 1
  for pid in $controller_pid $odom_pid $fastlio_pid $livox_pid $agent_pid; do [ -n "$pid" ] && kill -KILL "$pid" 2>/dev/null || true; done
}
trap cleanup INT TERM EXIT
wait_for_topic() {
  local topic="$1" label="$2" timeout_s="${3:-20}" elapsed=0
  echo "[info] waiting for $label"
  while [ "$elapsed" -lt "$timeout_s" ]; do
    if timeout 2s ros2 topic echo --once "$topic" >/dev/null 2>&1; then echo "[info] $label ready"; return 0; fi
    sleep 1; elapsed=$((elapsed + 1))
  done
  echo "[error] timeout waiting for $label"; return 1
}
require_running() { kill -0 "$1" 2>/dev/null || { echo "[error] $2 exited"; return 1; }; }
old_pids="$(pgrep -f 'MicroXRCEAgent udp4 -p 8888|car_state_takeoff|car_state_track_car|fastlio_px4_odom_bridge|fasterlio_mapping|livox_ros_driver2_node' || true)"
if [ -n "$old_pids" ]; then kill -TERM $old_pids 2>/dev/null || true; sleep 2; fi
stdbuf -oL -eL MicroXRCEAgent udp4 -p 8888 >"$log_dir/microxrce_agent.log" 2>&1 & agent_pid=$!
sleep 1; require_running "$agent_pid" "Micro XRCE-DDS Agent"
stdbuf -oL -eL ros2 launch livox_ros_driver2 msg_MID360_launch.py >"$log_dir/livox.log" 2>&1 & livox_pid=$!
wait_for_topic /livox/lidar "Livox lidar data" 25; require_running "$livox_pid" "Livox driver"
stdbuf -oL -eL ros2 launch faster_lio_ros2 mapping.launch.py >"$log_dir/fasterlio.log" 2>&1 & fastlio_pid=$!
wait_for_topic /Odometry "Faster-LIO odometry" 30; require_running "$fastlio_pid" "Faster-LIO"
stdbuf -oL -eL ros2 run px4_Offboard fastlio_px4_odom_bridge >"$log_dir/fastlio_px4_odom_bridge.log" 2>&1 & odom_pid=$!
wait_for_topic /fmu/out/vehicle_odometry "PX4 fused odometry" 15; require_running "$odom_pid" "Fast-LIO to PX4 bridge"
stdbuf -oL -eL ros2 run car_state_track_car car_state_track_car --config /workspace/px4_ws/src/car_state_track_car/config/land_on_car.yaml --skip-status-check --prearmed >"$log_dir/car_state_land_on_car.log" 2>&1 & controller_pid=$!
sleep 1; require_running "$controller_pid" "land-on-car controller"
echo "[ready] trigger: ros2 topic pub --once /car/state std_msgs/msg/String \"{data: 'Set off for Task Two'}\""
echo "[ready] MaixCam2 horizontal tracking, 0.13 m/s controlled descent, 3 s no-height-change disarm, wait 5 s, rearm, reclimb, return and land."
echo "[logs] $log_dir"
while true; do
  require_running "$agent_pid" "Micro XRCE-DDS Agent" || exit 1
  require_running "$livox_pid" "Livox driver" || exit 1
  require_running "$fastlio_pid" "Faster-LIO" || exit 1
  require_running "$odom_pid" "Fast-LIO to PX4 bridge" || exit 1
  require_running "$controller_pid" "land-on-car controller" || exit 1
  sleep 2
done
