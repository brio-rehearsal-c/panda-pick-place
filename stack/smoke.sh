#!/bin/bash
# Smoke test without a simulator: ros2_control's mock hardware stands in for the robot.
set -eo pipefail
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "${WS_INSTALL_DIR:-/root/ws/install}/local_setup.bash"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$(ros2 pkg prefix moveit_resources_panda_moveit_config)/share/moveit_resources_panda_moveit_config/config"
export USE_SIM_TIME=false
mkdir -p /tmp/pick_place_queue

ros2 launch "${HERE}/move_group.launch.py" use_sim_time:=false > /tmp/move_group.log 2>&1 &
sleep 6
ros2 run controller_manager ros2_control_node --ros-args --params-file "${CONFIG}/ros2_controllers.yaml" \
  -r /controller_manager/robot_description:=/robot_description > /tmp/control.log 2>&1 &
sleep 4
for c in joint_state_broadcaster panda_arm_controller panda_hand_controller; do
  ros2 run controller_manager spawner "$c" --controller-manager /controller_manager || { cat /tmp/control.log; exit 1; }
done
python3 "${HERE}/request.py" '{"robot":"robot","instruction":"press","job":{"press":[2.6,-0.13,0.9]},"start":{"robot":[2.02,-0.1,12.0]}}'
PICK_PLACE_BASE_Z=0.5 timeout 120 python3 -u "${HERE}/pick_place_server.py" --once --ros-args -p use_sim_time:=false \
  || { echo "SMOKE FAILED (press)"; tail -n 80 /tmp/move_group.log; exit 1; }
python3 "${HERE}/request.py" '{"robot":"robot","instruction":"reach","job":{"press":[2.5,-0.13,0.95]},"start":{"robot":[1.98,-0.15,-10.0]}}'
PICK_PLACE_PRESS_MODE=reach PICK_PLACE_BASE_Z=0.5 timeout 120 python3 -u "${HERE}/pick_place_server.py" --once --ros-args -p use_sim_time:=false \
  || { echo "SMOKE FAILED (reach)"; tail -n 80 /tmp/move_group.log; exit 1; }
python3 "${HERE}/request.py" '{"robot":"robot","instruction":"smoke","job":{"pick":[1.5,1.0,0.65],"place":[1.3,1.4,0.65]},"start":{"robot":[1.0,1.0,0.0]}}'
PICK_PLACE_BASE_Z=0.2 timeout 240 python3 -u "${HERE}/pick_place_server.py" --once --ros-args -p use_sim_time:=false \
  || { echo "SMOKE FAILED (pick and place, arm moved and turned)"; tail -n 150 /tmp/move_group.log; exit 1; }
# Our own cell exactly as Brio runs it: table and pad known to the planner, Pilz PTP between points.
python3 "${HERE}/request.py" '{"robot":"robot","instruction":"cell","job":{"pick":[0.58,-0.22,0.425],"place":[0.5,0.25,0.435]},"start":{"robot":[0.0,0.0,0.0]}}'
if PICK_PLACE_BASE_Z=0.0 PICK_PLACE_PICK_Z=0.425 PICK_PLACE_PLACE_Z=0.435 PICK_PLACE_GRASP_DZ=0.008 \
   PICK_PLACE_OBSTACLES_FILE="${HERE}/cell_world.json" \
   timeout 240 python3 -u "${HERE}/pick_place_server.py" --once --ros-args -p use_sim_time:=false | tee /tmp/cell.log \
   && [ "$(grep -c '(pilz)' /tmp/cell.log)" -ge 2 ]; then
  echo "SMOKE PASSED"
else
  echo "SMOKE FAILED"; tail -n 150 /tmp/move_group.log; tail -n 40 /tmp/control.log; exit 1
fi
