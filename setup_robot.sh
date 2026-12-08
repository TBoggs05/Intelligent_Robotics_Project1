#!/bin/bash
read -rp "Enter robot name: " roboName
#In a terminal, ssh into turtlebot of choice
gnome-terminal --tab -- bash -c '
eval "ssh student@${1}.cs.nor.ou.edu"
exec bash
' bash "$roboName"
#In a 2nd terminal, run the robot-setup and build the project.
gnome-terminal --tab -- bash -c '
set -e
read -rp "(2ND) enter anything once the last terminal finishes its job: " check
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"

eval "colcon build --symlink-install"
exec bash
' bash "$roboName"
#ros2 run computer_vision object_detection is replaced with taskset -c 0-1 ros2 run computer_vision object_detection to force to run on threads 0-1
#In a 3rd terminal, run the robot-setup, source venv and setup.bash, export python overload and run
gnome-terminal --tab -- bash -c '
read -rp "(3RD) enter anything once the last terminal finishes its job: " check
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"
source install/setup.bash
cd src/computer_vision
source .venv/bin/activate
    export PYTHONPATH="$(python3 -c "import sysconfig; print(sysconfig.get_paths()[\"purelib\"])"):$PYTHONPATH"

taskset -c 0-1 ros2 run computer_vision object_detection &
ros2 run computer_vision context_manager &
wait
exec bash
' bash "$roboName"

#In a 4th terminal, run the visualization tool. Make sure to select Yolo topic.
gnome-terminal --tab -- bash -c '
set -e
read -rp "(4TH) enter anything once the last terminal finishes its job: " check
GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")


eval "$GEN_COMMANDS"

ros2 run rqt_image_view rqt_image_view
exec bash
' bash "$roboName"

# In a 5th terminal, run Ollama on the remaining CPUs
gnome-terminal --tab -- bash -c '
taskset -c 2-7 "$HOME/ollama/bin/ollama" serve
exec bash
'

# In a 6th terminal, configure and run the NLP/RAG node.
gnome-terminal --tab -- bash -c '
set -e

read -rp "(6TH) enter anything once Ollama and others are running: " check

GEN_COMMANDS=$(/bin/bash robot-setup.sh "${1}" <<< "${1}" | grep -v "Run the following in order:")

eval "$GEN_COMMANDS"

source install/setup.bash

cd src/nlp_pckg
source .venv/bin/activate

export PYTHONPATH="$(python3 -c "import sysconfig; print(sysconfig.get_paths()[\"purelib\"])"):$PYTHONPATH"

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1

python -m nlp_pckg.main

exec bash
' bash "$roboName"