#!/bin/bash
# Start the whole stack: MoveIt 2, then the pick-and-place server. Runs as root, sources ROS itself.
set -eo pipefail
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "${WS_INSTALL_DIR:-/root/ws/install}/local_setup.bash"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USE_SIM_TIME="${USE_SIM_TIME:-true}"
mkdir -p /tmp/pick_place_queue
ros2 launch "${HERE}/move_group.launch.py" use_sim_time:="${USE_SIM_TIME}" &
sleep 8
exec python3 -u "${HERE}/pick_place_server.py" --ros-args -p use_sim_time:="${USE_SIM_TIME}" "$@"
