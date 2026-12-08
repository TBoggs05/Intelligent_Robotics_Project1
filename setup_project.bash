#!/usr/bin/env bash

export CVMAP_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

pjws() {
  cd "$CVMAP_WORKSPACE" || return
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  source setup_local_nav2.bash || return
  export ROS_SUPER_CLIENT=False
}

pjmap() (
  pjws || return
  export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  if [[ ${1:-} == --no-nlp ]]; then
    shift
    ros2 launch reactive_navigation project2_robotlaunch.py \
      "map:=$CVMAP_WORKSPACE/my_map.yaml" reactive:=false "$@"
    return
  fi
  mkdir -p "$CVMAP_WORKSPACE/log" || return
  set +m
  local launch_pid chat_pid
  trap 'if [[ -n ${chat_pid:-} ]]; then kill -TERM "$chat_pid" 2>/dev/null || :; wait "$chat_pid" 2>/dev/null || :; fi; if [[ -n ${launch_pid:-} ]]; then kill -TERM -- "-$launch_pid" 2>/dev/null || :; wait "$launch_pid" 2>/dev/null || :; fi' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  (
    trap - EXIT INT TERM
    exec setsid ros2 launch reactive_navigation project2_robotlaunch.py \
      "map:=$CVMAP_WORKSPACE/my_map.yaml" reactive:=false "$@"
  ) > "$CVMAP_WORKSPACE/log/pjmap_latest.log" 2>&1 &
  launch_pid=$!
  (
    trap - EXIT INT TERM
    exec ros2 run nlp_pckg nlp_node
  ) <&0 &
  chat_pid=$!
  wait "$chat_pid"
)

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