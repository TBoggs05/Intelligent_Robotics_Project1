### Add to .bashrc
source /opt/ros/jazzy/setup.bash
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=0
export GZ_PARTITION="turtlebot_sim"


## shortcuts
# build project
bp() {
    cd ~/cs5023-project && \
    colcon build --symlink-install
}

# software/sim launch
sl() {
    source install/setup.bash && \
    ros2 launch project sim.launch.py
}

# pixi launch
pl() {
    pixi run build && \
    pixi run launch
}

# remote control (for matamata)
rc() {
    unset ROS_LOCALHOST_ONLY && \
    export ROS_DOMAIN_ID=8 && \
    export ROS_DISCOVERY_SERVER=";;;;;;;;10.194.16.61:11811;" && \
    export ROS_SUPER_CLIENT=True && \
    ros2 daemon stop && \
    ros2 daemon start && \
    export ROS_SUPER_CLIENT=False ### MAKE SURE TO INCLUDE MORE CONSISTENT
}

# remote control backup (for leatherback)
rcb() {
    unset ROS_LOCALHOST_ONLY && \
    export ROS_DOMAIN_ID=6 && \
    export ROS_DISCOVERY_SERVER=";;;;;;10.194.16.40:11811;" && \
    export ROS_SUPER_CLIENT=True && \
    ros2 daemon stop && \
    ros2 daemon start && \
    export ROS_SUPER_CLIENT=False ### MAKE SURE TO INCLUDE MORE CONSISTENT
}

# remote control backup (for softshell)
rcs() {
    unset ROS_LOCALHOST_ONLY && \
    export ROS_DOMAIN_ID=9 && \
    export ROS_DISCOVERY_SERVER=";;;;;;;;;10.194.16.59:11811;" && \
    export ROS_SUPER_CLIENT=True && \
    ros2 daemon stop && \
    ros2 daemon start && \
    export ROS_SUPER_CLIENT=False ### MAKE SURE TO INCLUDE MORE CONSISTENT
}

# visualize pathing
vp() {
    export ROS_SUPER_CLIENT=True && \
    ros2 launch turtlebot4_viz view_navigation.launch.py use_sim_time:=false
}

alias pj="cd src/project"
alias se="source install/setup.bash"

# control bot
alias cbot="ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true"
alias cb="ros2 run teleop_twist_keyboard teleop_twist_keyboard –ros-args -p stamped:=true -r cmd vel:=/teleop"


# ssh into matamata and leatherback
alias rrs="ssh student@matamata.cs.nor.ou.edu"
alias rrsb="ssh student@leatherback.cs.nor.ou.edu"
alias sshs="ssh student@softshell.cs.nor.ou.edu"


#SSH COMMAND
alias rs="turtlebot4-daemon-restart"





### TURTLEBOT4 CONNECT COMMANDS
# connect to turtlebot
ssh student@<nameFromRobot>.cs.nor.ou.edu 
(password: student)

# restart turtlebot when ‘ssh’ed in
turtlebot4-daemon-restart

# how to find commands to connect terminal to turtlebot
robot-setup.sh

### ULTIMATE KILL COMMAND
pkill -9 -f parameter_bridge
pkill -9 -f ros2
pkill -9 -f gz
fastdds shm clean
ros2 daemon stop
ros2 daemon start

### slambox startup
ros2 lifecycle set /slam_toolbox configure
ros2 lifecycle set /slam_toolbox activate

### Apps to Start
# run turtlesim and controls for turtle sim
ros2 run turtlesim turtlesim_node
ros2 run turtlesim turtle_teleop_key

# run simulation
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py

# run controls for simulation
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true

# run rviz2 view model (To inspect the model and sensor data)
ros2 launch turtlebot4_viz view_model.launch.py

# run rviz2 view robot (For a top down view of the robot in its environment)
ros2 launch turtlebot4_viz view_robot.launch.py

# launch raw rviz2
rviz2

# launch TB4 simulation
ros2 launch nav2_bringup tb4_simulation_launch.py headless:=True slam:=True

# save tb4_map info
ros2 run nav2_map_server map_saver_cli -f /home/maxw0076/tb4_map_sim

# launch nav2 system
ros2 launch nav2_bringup tb4_simulation_launch.py headless:=False localization:=True

# run node graph app
ros2 run rqt_graph rqt_graph

# run rqt
rqt

# run rqt console (for logging)
ros2 run rqt_console rqt_console

### More Info cmds
# All important info lists
ros2 node list 
ros2 topic list (-t for type of message (subs and publ. Must set up same message type))
ros2 service list (-t)
ros2 param list
ros2 action list (-t)

# find detailed info on a particular node
ros2 node info /my_turtle

# find detailed info on a particular topic
ros2 topic info /turtle1/cmd_vel --verbose

# see examplesof topic publishing live
ros2 topic echo /scan


# find structure of particular topic message type (works for service and action types as well)
ros2 interface show geometry_msgs/msg/Twist

# get and set param value
ros2 param get /turtlesim background_g
ros2 param set /turtlesim background_r 150

# dump and load all params from a node
ros2 param dump /turtlesim (optional: “> turtlesim.yaml” [puts params in a yaml which can be loaded later to recreate node state])

ros2 param load /turtlesim turtlesim.yaml

# run & load params
ros2 run turtlesim turtlesim_node --ros-args --params-file turtlesim.yaml


### Direct control cmds
# publish directly to a topic
ros2 topic pub /turtle1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 2.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 1.8}}" (--rate 1 [1 Hz], --once [run command once])

# Call a service directly
ros2 service call /clear std_srvs/srv/Empty
ros2 service call /spawn turtlesim/srv/Spawn "{x: 2, y: 2, theta: 0.2, name: ''}"

# Send action goals
ros2 action send_goal /turtle1/rotate_absolute turtlesim/action/RotateAbsolute "{theta: 1.57}" (--feedback [for frame by frame progress of action])


### Recording and playing actions
# record actions done in topic
ros2 bag record /turtle1/cmd_vel
ros2 bag record -o subset /turtle1/cmd_vel /turtle1/pose #(multiple topics and output set to ‘subset’)

# play records
ros2 bag play subset

# you can do the same with services
ros2 bag record --service /add_two_ints
ros2 bag record --all-services #(or --service <service> if you know the specific service to record)
ros2 bag play --publish-service-requests rosbag2_2026_08_31-20_59_32/


### Workspace commands
# building your workspace
colcon build #--symlink-install (saves you from having to rebuild every time you tweak python scripts)
colcon build --packages-select my_package

# run local setup (in separate cmd window)
source install/setup.bash

# launch code pr1 (rn)
ros2 launch proj1 sim.launch.py

# creating a package
ros2 pkg create --build-type ament_cmake --license Apache-2.0 --node-name my_node my_package
ros2 pkg create --build-type ament_cmake --license Apache-2.0 cpp_srvcli --dependencies rclcpp example_interfaces



### Debug
ros2 doctor  # optional: --report (for full report)







### bashrc shortcuts
bp() {
    cd ~/cs5023-proj1 && \
    colcon build --symlink-install && \
    source install/setup.bash
}

alias sl="ros2 launch proj1 sim.launch.py"












