#!/bin/bash
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source training_ws/install/local_setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/training_ws/install/training_sim/lib:/opt/ros/jazzy/lib"
export ROS_LOG_DIR="$PWD/outputs/roslog" ROS_DOMAIN_ID="${ASSESSMENT_DOMAIN:-87}"
# spawner 需要可写的锁目录。保留用户指定的 ROS_HOME。
if [[ -z ${ROS_HOME:-} && -d "$HOME/.ros" && ! -w "$HOME/.ros" ]]; then
  export ROS_HOME="$PWD/outputs/ros_home"
fi
export PYTHONUNBUFFERED=1
mode=${1:-pickup}
case "$mode" in
  pickup|vision|keyboard) ;;
  *) echo "Use keyboard, pickup or vision"; exit 2 ;;
esac
control_bin=training_ws/install/training_control/lib/training_control
case "$mode/${PUBLIC_IMPL:-cpp}" in
  keyboard/cpp) task=("$control_bin/keyboard_check") ;;
  keyboard/python) task=(python3 offline/keyboard.py) ;;
  pickup/cpp) task=("$control_bin/pickup_cpp") ;;
  vision/*) task=(training_ws/install/training_vision/lib/training_vision/align.py) ;;
  *) echo "Use PUBLIC_IMPL=cpp. Only keyboard also supports PUBLIC_IMPL=python." >&2; exit 2 ;;
esac
if [[ $mode == vision && ! -x "$control_bin/pickup_cpp" ]]; then
  echo "Missing pickup_cpp. Run bash run.sh build first." >&2
  exit 1
fi
if ! command -v "${task[0]}" >/dev/null; then
  echo "Missing ${task[0]}. Run bash run.sh build first." >&2
  exit 1
fi
spawn=start
if [[ $mode == pickup ]]; then spawn=pickup; fi
sim_output="$PWD/outputs/$mode"
if [[ -e "$sim_output" ]]; then
  mkdir -p outputs/previous
  mv "$sim_output" "outputs/previous/$mode-$(date +%s%N)"
fi
mkdir -p "$sim_output/frames"
export SIM_OUTPUT="$sim_output"
pids=()
cleanup(){
  kill -INT "${pids[@]}" 2>/dev/null || true
  sleep 0.6
  kill -TERM "${pids[@]}" 2>/dev/null || true
  wait || true
}
trap cleanup EXIT
/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher outputs/local.urdf --ros-args -p use_sim_time:=true >"$sim_output/rsp.log" 2>&1 &
pids+=($!)
training_ws/install/training_local/lib/training_local/room "outputs/$spawn.sdf" outputs/local.urdf training_ws/src/training_control/config/controllers.yaml "$PWD/training_ws/src/training_sim/assets/labels" >"$sim_output/room.log" 2>&1 &
pids+=($!)
timeout 40s /opt/ros/jazzy/lib/controller_manager/spawner joint_state_broadcaster base arm --controller-manager-timeout 25 -p "$PWD/training_ws/src/training_control/config/controllers.yaml" >"$sim_output/controllers.log" 2>&1
if [[ $mode == vision ]]; then
  "$control_bin/pickup_cpp" --ros-args -p use_sim_time:=true -p serve:=true >"$sim_output/arm.log" 2>&1 &
  pids+=($!)
fi
echo "Running ${task[*]}"
case "$mode" in
  keyboard) timeout 25s "${task[@]}" ;;
  pickup) timeout 55s "${task[@]}" --ros-args -p use_sim_time:=true ;;
  vision) timeout 420s "${task[@]}" --ros-args -p use_sim_time:=true -p save_dir:="$sim_output" ;; # 两次服务发现、动作和对准上限合计 410 s
esac >"$sim_output/task.log" 2>&1
sleep 1
python3 offline/verify.py "$sim_output" "$mode"
