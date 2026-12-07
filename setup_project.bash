#!/usr/bin/env bash

export CVMAP_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

pjws() {
  cd "$CVMAP_WORKSPACE" || return
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  source setup_local_nav2.bash || return
  export ROS_SUPER_CLIENT=False
}

pjmap() {
  pjws || return
  ros2 launch reactive_navigation project2_robotlaunch.py \
    "map:=$CVMAP_WORKSPACE/my_map.yaml" reactive:=false "$@"
}

pjwaypoint() {
  pjws || return
  ros2 run reactive_navigation tour_guide_node --map "$CVMAP_WORKSPACE/my_map.yaml" "$@"
}

pjteleop() {
  pjws || return
  ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -p stamped:=true -r cmd_vel:=/keyboard_input
}

pjcommand() {
  if [[ $# -eq 0 ]]; then
    printf '%s\n' 'Usage: pjcommand give tour | continue tour | go <POI> | cancel' >&2
    return 2
  fi
  pjws || return
  local message
  message=$(python3 -c 'import json, sys; print(json.dumps({"data": " ".join(sys.argv[1:])}))' "$@") || return
  ros2 topic pub --once --max-wait-time-secs 5 /tour/command std_msgs/msg/String "$message"
}

pjtour() {
  pjws || return
  ros2 run reactive_navigation tour_terminal 'give tour'
}
pjcontinue() {
  pjws || return
  ros2 run reactive_navigation tour_terminal 'continue tour'
}
pjgo() {
  if [[ $# -eq 0 ]]; then
    printf '%s\n' 'Usage: pjgo <POI>' >&2
    return 2
  fi
  pjcommand go "$@"
}
pjcancel() { pjcommand cancel; }
pjstatus() {
  pjws || return
  ros2 topic echo /tour/status std_msgs/msg/String
}