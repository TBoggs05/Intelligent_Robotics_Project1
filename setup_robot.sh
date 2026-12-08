#!/bin/bash
read -rp "Enter robot name: " roboName
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
#In a terminal, ssh into turtlebot of choice
gnome-terminal --tab -- bash -c '
cd "$2"
eval "ssh student@${1}.cs.nor.ou.edu"
exec bash
' bash "$roboName" "$workspace"
#In a 2nd terminal, run the robot-setup and build the project.
gnome-terminal --tab -- bash -c '
set -e
read -rp "(2ND) enter anything once the last terminal finishes its job: " check
cd "$2"
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select reactive_navigation computer_vision
exec bash
' bash "$roboName" "$workspace"

#In a 3rd terminal, run the robot-setup, source venv and setup.bash, export python overload and run
gnome-terminal --tab -- bash -c '
read -rp "(3RD) enter anything once the last terminal finishes its job: " check
cd "$2"
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
source .venv/bin/activate
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):$PYTHONPATH"
ros2 launch computer_vision vision.launch.py
exec bash
' bash "$roboName" "$workspace"
#In a 4th terminal, run the visualization tool. Make sure to select Yolo topic.
gnome-terminal --tab -- bash -c '
set -e
read -rp "(4TH) enter anything once the last terminal finishes its job: " check
cd "$2"
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"

source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run rqt_image_view rqt_image_view
exec bash
' bash "$roboName" "$workspace"