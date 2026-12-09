# Intelligent Robotics — CVMAP (Navigation, Tour Guide & Computer Vision)

**Team:** Trace Boggs, Luis Cardenas, Jackson Dunlap

**ROS Version:** ROS 2 Jazzy

**Workspace:** `~/Major_Project_Branch`

---

## Unified Robot Launch

With ROS 2 Jazzy, `colcon`, Python venv support, `flock`, `setsid`, and
the workstation's `robot-setup.sh` available, run:

```bash
~/Major_Project_Branch/setup_robot.sh
```

Enter the robot name when prompted. The script configures the robot network,
and builds the navigation, vision, and NLP packages. Ollama must already be
running on the remote machine with the `llama3.2:3b` model available.
It launches the saved map and RViz, the camera detector and context manager,
and the chat prompt. On first use it creates separate Python environments and
downloads missing CPU dependencies and models; this requires internet access
and several gigabytes of free space.

In RViz, undock the robot, use **2D Pose Estimate** to set its actual position
and heading, and confirm the laser scan aligns with the map. Wait for Nav2 to
be active before asking for a tour or sending a destination. Keep the robot
supervised and use its physical safety controls when necessary.

Use the chat prompt to say, for example, `start a tour`, `next stop`, or `take
me to the bathroom`. To stop a goal, say `stop moving` and confirm that the
robot has stopped. Type `quit` or press Ctrl-C to stop the launch. Navigation
and vision output are saved in `log/navigation.log` and `log/vision.log`.

The launcher uses ignored `.robot_build/` and `.robot_install/` directories so
it can run from any checkout without overwriting existing install artifacts.
The waypoint file stores a map path relative to itself. For a headless test,
pass `rviz:=false` to the script. Stop any existing navigation launch for the
same robot before starting this one.

The sections below also describe the individual package and `pjmap` workflows.

---

## 1. One-Time Setup & Build

### Build the ROS Workspace

Only rebuild when you change package code or launch files:

```bash
cd ~/Major_Project_Branch
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select reactive_navigation computer_vision nlp_pckg
source install/setup.bash
```

After updating the project, stop any old project launch and rebuild before
starting it again. `--symlink-install` links Python sources, but does not
restart nodes that are already running. Use a fresh terminal to avoid an old
workspace overlay or previously defined shortcut.

### Enable Shell Shortcuts

Add this line to `~/.bashrc` (or run it in each terminal) to enable `pjmap`, `pjtour`, `pjcontinue`, `pjgo`, `pjcancel`, `pjstatus`, `pjteleop`, and `pjwaypoint`:

```bash
source "$HOME/Major_Project_Branch/setup_project.bash"
```

### NLP Environment

The chat node requires the Python packages `sentence-transformers`, `numpy`, and
`ollama`, plus a running Ollama service with the `llama3.2:3b` model available.
For example, in the workspace:

```bash
python3 -m venv --system-site-packages src/nlp_pckg/.venv
source src/nlp_pckg/.venv/bin/activate
python -m pip install --index-url https://download.pytorch.org/whl/cpu torch
python -m pip install 'numpy<2' sentence-transformers ollama
python -m pip install --upgrade filelock
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')${PYTHONPATH:+:$PYTHONPATH}"
```

Activate the environment and export `PYTHONPATH` in each terminal that runs
`pjmap`. The client connects to `http://10.194.16.33:11434`, configured in
`src/nlp_pckg/nlp_pckg/llama_interface.py`. Make sure the Ollama service on
that machine is reachable from the robot and has the model installed. On the
remote machine, download the model once:

```bash
ollama pull llama3.2:3b
```

### Computer Vision Python Environment (Only needed for YOLO/CV)

NumPy must stay below 2 for ROS Jazzy's `cv_bridge`:
You should be able to just run the last line. Also,
the venv should live in computer_vision/.venv, not global to the whole program, so that other packages get their own venv.
".venv/bin/pip install "numpy<2" opencv-python ultralytics"
Remember to call the following when launching after sourcing in terminal:
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):$PYTHONPATH"
Makes ros not use system libraries and actually uses what we have here.
```bash
cd ~/Major_Project_Branch
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torch==2.15.0' 'torchvision==0.29.2'
.venv/bin/python -m pip install 'numpy<2' 'ultralytics==8.4.230'
```

## 2. Running the Robot (Saved-Map Tour & Navigation)

**Important:** In every new desktop terminal, run `robot-setup.sh`, select your robot, and run the exact unset/export and `ros2 daemon stop; ros2 daemon start` commands it prints. Do not mix `rc`/`rcb`/`rcs` shortcuts unless you are certain they match the same robot.

### Terminal 1 — Launch Map, Nav2 & Tour Coordinator

In a fresh desktop terminal, run `robot-setup.sh`, select the robot, and run
the commands it prints. Then source the current shortcuts and launch:

```bash
source "$HOME/Major_Project_Branch/setup_project.bash"
type pjmap
pjmap
```

`type pjmap` should show the function from `setup_project.bash`, including
`reactive:=false`. Source the script again in any terminal that was open
before it was updated; sourcing does not replace a launch already running.
`pjmap` starts the ROS launch in the background and opens the chat prompt in
this terminal. ROS output is written to `log/pjmap_latest.log`. Type `quit` or
press Ctrl-C to stop the chat and launch. Use `pjmap --no-nlp` for the original
foreground ROS launch without chat.

- **Default behavior:** Starts idle (no autonomous wandering). Bumper stops, `pjteleop`, and Nav2 goals remain active.
- **Opt-in roaming:** `pjmap reactive:=true`
- **Opt-in exit on bumper hit:** `pjmap exit_on_collision:=true`
- **Headless / no RViz:** `pjmap rviz:=false`

Next step in RViz:

1. Undock the robot.
2. Click **2D Pose Estimate** and place the robot at its real position/heading on the map.
3. Confirm laser scans align with the map before sending goals.

Wait for localization and Nav2 to become active before asking for a tour. The
chat reports the closest POI after the coordinator accepts a tour command, or
an error if localization or navigation is not ready. An error does not start a
tour; resolve it and ask again.

The robot should remain stopped after the pose estimate until a tour, Nav2, or
teleop command is sent. If it moves unexpectedly, stop it safely and stop the
launch; do not rely on these checks as a safety system. In another terminal,
configure the same robot network, source `setup_project.bash`, and run:

```bash
pjws
ros2 pkg prefix reactive_navigation
ros2 param get /robot_brain autonomous_enabled
ros2 node list
ros2 topic info /cmd_vel --verbose
ros2 topic echo /robot_state --once
```

The package prefix should be this workspace's `install/reactive_navigation`,
and `autonomous_enabled` should be `False`. With a fresh pose and no goal or
teleop input, `/robot_state` should report `data: 9` (idle); `data: 8` means
localization is not ready. Look for duplicate `robot_brain` nodes or another
publisher sending motion commands to `/cmd_vel`, and stop competing launches
or teleop publishers before trying again. An active Nav2 goal can resume after
teleop times out; cancel the goal and confirm it has stopped before retesting.

Before a supervised navigation test, check the Nav2 velocity routing:

```bash
ros2 lifecycle get /collision_monitor
ros2 lifecycle get /velocity_smoother
ros2 topic info /cmd_vel_nav --verbose
ros2 topic info /cmd_vel_smoothed --verbose
ros2 topic info /cmd_vel_nav_filtered --verbose
```

The collision monitor and velocity smoother must both be active. The collision
monitor must be the only publisher of
`/cmd_vel_nav_filtered`; the robot brain must subscribe to it. The velocity
smoother should subscribe to `/cmd_vel_nav` and publish `/cmd_vel_smoothed`,
which the collision monitor consumes. On a discovery-server network,
`ros2 node info --no-daemon` can show an incomplete endpoint list; check the
topics and lifecycle states above instead. Stop and investigate if these do not
match, or if localization, scan data, or motion is unreliable. Do not disable
the collision monitor to make navigation move.

The monitor filters Nav2 velocity commands only. Higher-priority teleop,
reactive obstacle avoidance, and bumper recovery commands are issued by the
robot brain directly and do not pass through Nav2's collision monitor. Keep the
robot supervised and use its physical safety controls when necessary.

### Terminal 2 — Tour & Waypoint Commands

After running `robot-setup.sh`:

```bash
pjtour                  # Start tour (navigates to closest of the 4 tour POIs)
pjcontinue              # Navigate to closest remaining unvisited tour POI
pjgo "Bathroom"         # Navigate directly to any saved POI (does not alter tour list)
pjcancel                # Cancel the current coordinator goal
pjstatus                # Stream tour & robot state (Ctrl-C only stops the display)
pjwaypoint list         # List all saved POIs
```

`pjtour` and `pjcontinue` print the closest POI, then wait for arrival or an
error. After a successful arrival, the stop is removed from the remaining tour
list; run `pjcontinue` to visit the closest remaining stop. The last arrival
prints `Tour complete.` A failed or canceled stop remains available to retry.

Nav2 uses position-only arrival checking: the default tolerance is 0.40 m from
the planned path endpoint, regardless of the saved heading. This applies to
all Nav2 goals using the default goal checker, including RViz goals. To adjust
it, restart the launch with, for example, `pjmap goal_xy_tolerance:=0.55`.
The saved waypoint headings are retained. The MPPI path controller is configured
for forward-only motion to avoid the Create 3 backup limit, but Nav2 recovery
behaviors can still request a backup. Nav2's planner can choose a reachable path endpoint
up to its configured tolerance from the requested POI, so the final position
can be farther than 0.40 m from that POI. Collision protection and the Create 3
backup safety limit remain enabled.

These commands keep Terminal 2 occupied while the robot navigates. To cancel,
run `pjcancel` in another robot-configured terminal and confirm the result.
Ctrl-C only stops the terminal display; it does not cancel the Nav2 goal.
`pjgo` and `pjcancel` publish and return immediately; use `pjstatus` to monitor
them. Restart `pjmap` and re-source `setup_project.bash` after rebuilding.
Wait for `pjstatus` to show that navigation is no longer active before using
`pjteleop` or sending another goal.

Tour POIs: `Bathroom`, `ConocoPhilips_Student_Lounge`, `Dr_Hougens_office`, `Youngblood_Energy_Library`.

### Terminal 3 — Manual Teleop (Optional)

After running `robot-setup.sh`:

```bash
pjteleop
```

Publishes stamped Twist to `/keyboard_input` (never publish teleop directly to `/cmd_vel`).

Run `pjcancel` before taking manual control during a goal, otherwise Nav2 resumes when keyboard input times out.

When finished, Ctrl-C the launch and return the robot to its dock.

## 3. Running Computer Vision

In any terminal running the YOLO detector, run `robot-setup.sh` and expose `.venv` to ROS:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Major_Project_Branch
source install/setup.bash
source .venv/bin/activate
export PYTHONPATH="$(python3 -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])'):$PYTHONPATH"
```

**Combined Saved-Map + CV launch** (use instead of `pjmap`, not alongside it):

```bash
source setup_local_nav2.bash
ros2 launch computer_vision cvmap_robot.launch.py map:=$HOME/Major_Project_Branch/my_map.yaml
```

**Standalone CV only** (while `pjmap` is running in Terminal 1):

```bash
ros2 launch computer_vision vision.launch.py
```

**Defaults & Overrides:** Subscribes to `/oakd/rgb/preview/image_raw` and loads `yolov8s.pt`. Override with `camera_topic:=...` or `model_path:=...`.

**Published Topics:** `/yolo/visualization` (annotated image), `/robot_visual_context` (raw JSON detections), `/interpreted_context` (JSON context + `map` -> `base_link` robot pose).

## 4. Saving New Waypoints / Creating a New Map

### Save a Waypoint

With `pjmap` running and the robot localized at the desired physical position and heading:

```bash
pjwaypoint save <name>
# Overwrite an existing waypoint:
ros2 run reactive_navigation tour_guide_node save <name> --overwrite
```

Waypoints are stored in `my_map.waypoints.yaml` beside `my_map.yaml`.

### Create a New SLAM Map

Run mapping mode (no `map:=` argument):

```bash
ros2 launch reactive_navigation project2_robotlaunch.py
```

Drive/explore, then save the map in another terminal:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/Major_Project_Branch/my_map
```

## 5. NLP Team Interface (ROS 2 Topics)

Configure the NLP node on the same ROS domain/discovery server as the robot. Both topics use `std_msgs/msg/String`.

### Send Commands — `/tour/command`

Reliable, volatile, depth 10:

- `give tour` — resets and starts nearest-neighbor tour across the 4 POIs.
- `continue tour` — advances to the closest remaining unvisited POI.
- `go <POI name>` (or `go to <POI name>`) — direct single-POI navigation.
- `cancel` — cancels the active coordinator goal.

A `go <POI name>` command during a coordinator goal cancels that goal and starts
the detour after cancellation. An interrupted tour stop stays in the remaining
list; use `continue tour` after the detour to resume.

Plain-text commands remain supported. A client may instead publish JSON such as
`{"command":"give tour","request_id":"unique-id"}`; the response and later
goal result include that ID in the status JSON. Plain-text commands have a
null `request_id`. Use unique IDs to distinguish responses from old status
snapshots; a busy rejection is reported with the rejected command's ID.

```bash
ros2 topic pub --once /tour/command std_msgs/msg/String '{data: "give tour"}'
```

### Receive State — `/tour/status`

Reliable, transient-local, depth 10; republished every 1s:

```json
{
  "state": "arrived",
  "destination": "Bathroom",
  "tour_active": true,
  "remaining": ["ConocoPhilips_Student_Lounge", "Dr_Hougens_office", "Youngblood_Energy_Library"],
  "visited": ["Bathroom"],
  "error": null,
  "request_id": "unique-id",
  "control_state": "idle",
  "nav2_active": false,
  "ready_for_qa": true
}
```

- `state`: `idle` | `navigating` | `arrived` | `tour_complete`
- `ready_for_qa`: true only after a successful arrival/completion when the robot brain is idle and no Nav2 goal is active.
- Failed or canceled legs stay in `remaining` and can be retried with `continue tour`.

## 6. Quick Troubleshooting

**Robot topics missing (`/scan`, `/tf`, `/odom`):** SSH into the robot (`ssh student@<robotname>.cs.nor.ou.edu`, password student), check `ros2 topic list`, and run `turtlebot4-daemon-restart` (or `ros2 launch turtlebot4_bringup robot.launch.py` if still missing).

**Saved map is blank in RViz:** Check `log/pjmap_latest.log` for repeated
`Waiting for service map_server/get_state` messages. They indicate that
localization startup is waiting for ROS service discovery; RViz cannot display
the saved map until the map server activates. In a terminal configured for the
same robot, check `ros2 lifecycle get /map_server` and look for duplicate
`robot_brain` or `tour_coordinator` nodes. Stop any active goal and make the
robot safe before stopping stale launches. Do not send navigation goals until
the map is visible, the map server is active, and localization is ready.

**Tour pauses or stutters after selecting the next POI:** Nav2 previously
commanded reverse motion until the Create 3 reached its backup limit. The base
then stopped moving while Nav2 repeatedly reported `Failed to make progress`
and attempted recovery; the robot could reverse again after moving forward.
During a supervised test, check for `type: 0` (`BACKUP_LIMIT`) in new hazard
messages:

```bash
ros2 topic echo /hazard_detection --qos-durability volatile
```

The saved-map launch now sets MPPI `FollowPath.vx_min` to `0.0` so normal path
following does not command reverse. Rebuild and restart `pjmap`, then verify:

```bash
ros2 param get /controller_server FollowPath.vx_min
```

The value should be `0.0`. Nav2 recovery behaviors may still request a backup,
and other hazards or navigation failures can also stop the robot. Keep the
Create 3 backup limit and collision protection enabled, and cancel a stuck goal
with `pjcancel` before taking manual control.

**Check Nav2 & Localization health:**

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
```

Expect active on all three lifecycle nodes and 1 action server on `/navigate_to_pose`.

**Local Nav2 Lifecycle Overlay (`setup_local_nav2.bash`):** `pjmap` sources this automatically to work around a system `diagnostic_updater` ABI mismatch. If you ever need to recreate it on a new workstation:

```bash
mkdir -p "$HOME/.local/share/project1_ros_overlay/downloads"
cd "$HOME/.local/share/project1_ros_overlay/downloads"
apt download ros-jazzy-nav2-lifecycle-manager=1.3.13-1noble.20260921.025008
dpkg-deb -x ros-jazzy-nav2-lifecycle-manager_1.3.13-1noble.20260921.025008_amd64.deb ..
```
