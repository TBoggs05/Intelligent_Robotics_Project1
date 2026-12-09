#!/usr/bin/env bash
set -eo pipefail

# Resolve every project path relative to this script, not the caller's directory.
workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ros_setup="${CVMAP_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
nlp_venv="$workspace/src/nlp_pckg/.venv"
vision_venv="$workspace/src/computer_vision/.venv"
nav_pid=''
vision_pid=''
chat_pid=''

# Stop only processes started by this script.
cleanup() {
    trap - EXIT INT TERM HUP
    if [[ -n "$chat_pid" ]]; then
        kill -TERM "$chat_pid" 2>/dev/null || :
    fi

    # Navigation and vision each own a process group.
    for process_id in "$vision_pid" "$nav_pid"; do
        if [[ -n "$process_id" ]]; then
            kill -TERM -- "-$process_id" 2>/dev/null || :
        fi
    done
    for process_id in "$chat_pid" "$vision_pid" "$nav_pid"; do
        if [[ -n "$process_id" ]]; then
            wait "$process_id" 2>/dev/null || :
        fi
    done

    # A launch parent can exit before all of its children finish shutting down.
    for process_id in "$vision_pid" "$nav_pid"; do
        if [[ -n "$process_id" ]]; then
            kill -KILL -- "-$process_id" 2>/dev/null || :
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

# Check the host and prevent two unified launches for the same robot.
for tool in python3 colcon setsid flock robot-setup.sh; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        printf 'Required command not found: %s\n' "$tool" >&2
        exit 1
    fi
done
if [[ ! -f "$ros_setup" ]]; then
    printf 'ROS setup file not found: %s\n' "$ros_setup" >&2
    exit 1
fi
read -r -p 'Enter robot name: ' robot_name
if [[ ! "$robot_name" =~ ^[[:alnum:]_-]+$ ]]; then
    printf 'Invalid robot name.\n' >&2
    exit 1
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/cvmap-${UID}-${robot_name}.lock"
if ! flock -n 9; then
    printf 'A unified launch is already running for %s.\n' "$robot_name" >&2
    exit 1
fi

# Start from the ROS underlay, then extract the robot's network settings from
# robot-setup.sh without evaluating its output as shell code.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source "$ros_setup"
if ! robot_config=$(printf '%s\n' "$robot_name" | robot-setup.sh); then
    printf 'Robot setup failed for %s:\n%s\n' "$robot_name" "$robot_config" >&2
    exit 1
fi
robot_domain=$(printf '%s\n' "$robot_config" \
    | sed -n 's/^export ROS_DOMAIN_ID=\([0-9][0-9]*\)$/\1/p')
discovery_server=$(printf '%s\n' "$robot_config" \
    | sed -n 's/^export ROS_DISCOVERY_SERVER="\([^"]*\)"$/\1/p')
server_pattern='^;*[a-zA-Z0-9._-]+:[0-9]+;$'
if [[ -z "$robot_domain" || ! "$discovery_server" =~ $server_pattern ]]; then
    printf 'Could not determine ROS domain and discovery server for %s.\n%s\n' \
        "$robot_name" "$robot_config" >&2
    exit 1
fi
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID="$robot_domain" ROS_DISCOVERY_SERVER="$discovery_server"
export ROS_SUPER_CLIENT=True
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

# Refuse a second navigation controller for the same ROS domain, including one
# started from another workspace.
while read -r existing_pid existing_command; do
    case "$existing_command " in
        *'/lib/reactive_navigation/robot_brain '*|*'/lib/reactive_navigation/tour_coordinator '*)
            if [[ -r "/proc/$existing_pid/environ" ]]; then
                existing_domain=$(tr '\0' '\n' < "/proc/$existing_pid/environ" \
                    | sed -n 's/^ROS_DOMAIN_ID=//p')
                if [[ "${existing_domain:-0}" == "$robot_domain" ]]; then
                    printf 'A navigation node is already running in ROS domain %s (PID %s). %s\n' \
                        "$robot_domain" "$existing_pid" 'Stop the existing launch first.' >&2
                    exit 1
                fi
            fi
            ;;
    esac
done < <(ps -ww -eo pid=,args=)

# The CLI daemon uses super-client discovery; application nodes do not.
ros2 daemon stop >/dev/null 2>&1 || :
ros2 daemon start >/dev/null
export ROS_SUPER_CLIENT=False

# Build into private directories so tracked or previously generated install
# artifacts in the workspace are not overwritten.
cd "$workspace"
printf 'Building navigation, vision, and NLP packages...\n'
colcon build --symlink-install --build-base "$workspace/.robot_build" \
    --install-base "$workspace/.robot_install" \
    --packages-select reactive_navigation computer_vision nlp_pckg
source "$workspace/.robot_install/setup.bash"
source "$workspace/setup_local_nav2.bash"

# Keep NLP and vision dependencies separate. Both environments include system
# packages for ROS, and NumPy stays below 2 for Jazzy's cv_bridge.
prepare_environment() {
    local environment="$1" kind="$2"
    local nlp_import_check='
import filelock, numpy, ollama, sentence_transformers, torch
assert int(numpy.__version__.split(".")[0]) < 2
assert tuple(map(int, filelock.__version__.split(".")[:2])) >= (3, 15)
'
    local vision_import_check='
import cv2, cv_bridge, numpy, torch, torchvision, ultralytics
assert int(numpy.__version__.split(".")[0]) < 2
'
    if [[ ! -x "$environment/bin/python" ]]; then
        printf 'Creating %s Python environment...\n' "$kind"
        python3 -m venv --system-site-packages "$environment"
    fi
    if [[ "$kind" == 'NLP' ]]; then
        if ! "$environment/bin/python" -c "$nlp_import_check" >/dev/null 2>&1; then
            printf 'Installing NLP dependencies (internet required)...\n'
            "$environment/bin/python" -m pip install \
                --index-url https://download.pytorch.org/whl/cpu torch
            "$environment/bin/python" -m pip install \
                'numpy<2' sentence-transformers ollama 'filelock>=3.15'
        fi
    else
        if ! "$environment/bin/python" -c "$vision_import_check" >/dev/null 2>&1; then
            printf 'Installing vision dependencies (internet required)...\n'
            "$environment/bin/python" -m pip install \
                --index-url https://download.pytorch.org/whl/cpu torch torchvision
            "$environment/bin/python" -m pip install 'numpy<2' 'opencv-python<4.12' ultralytics
        fi
        "$environment/bin/python" -c "$vision_import_check"
    fi
}
prepare_environment "$nlp_venv" 'NLP'
prepare_environment "$vision_venv" 'vision'

mkdir -p "$workspace/log"

# Give each ROS process its own dependency path. Only the chat reads the terminal;
# navigation and vision write their output to separate log files.
nlp_site=$("$nlp_venv/bin/python" \
    -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
vision_site=$("$vision_venv/bin/python" \
    -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
ros_pythonpath="${PYTHONPATH:-}"
set +m
printf 'Starting navigation and vision. Set the initial pose in RViz before sending commands.\n'
setsid env PYTHONPATH="$ros_pythonpath" ros2 launch reactive_navigation project2_robotlaunch.py \
    "map:=$workspace/my_map.yaml" reactive:=false "$@" > "$workspace/log/navigation.log" 2>&1 &
nav_pid=$!
setsid env PYTHONPATH="$vision_site:$ros_pythonpath" ros2 launch computer_vision vision.launch.py \
    "waypoints_file:=$workspace/my_map.waypoints.yaml" > "$workspace/log/vision.log" 2>&1 &
vision_pid=$!
env PYTHONPATH="$nlp_site:$ros_pythonpath" OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    "$nlp_venv/bin/python" -m nlp_pckg.main <&0 &
chat_pid=$!

# Keep the session alive until chat exits or a required background service fails.
children=("$nav_pid" "$vision_pid" "$chat_pid")
exit_status=0
wait -n -p finished_pid "${children[@]}" || exit_status=$?
if [[ "$finished_pid" == "$nav_pid" ]]; then
    printf 'Navigation stopped; see %s/log/navigation.log\n' "$workspace" >&2
    exit 1
elif [[ "$finished_pid" == "$vision_pid" ]]; then
    printf 'Computer vision stopped; see %s/log/vision.log\n' "$workspace" >&2
    exit 1
fi
exit "$exit_status"