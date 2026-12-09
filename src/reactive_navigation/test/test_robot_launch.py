"""Tests for saved-map launch defaults and command ownership."""

import importlib.util
import json
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import time

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
    TimerAction,
)
from launch_ros.actions import Node as LaunchNode
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


@pytest.fixture
def robot_launch():
    """Load the physical robot launch module from source."""
    launch_path = Path(__file__).parents[1] / 'launch' / 'project2_robotlaunch.py'
    spec = importlib.util.spec_from_file_location('robot_launch', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_context(robot_launch, **overrides):
    """Resolve launch argument defaults without starting processes."""
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in robot_launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def test_default_reactive_mapping(robot_launch):
    """No map preserves reactive exploration and SLAM."""
    context = launch_context(robot_launch)
    assert context.launch_configurations['mapping'] == 'true'
    assert context.launch_configurations['reactive'] == 'true'
    assert context.launch_configurations['nav2'] == 'false'
    assert context.launch_configurations['rviz'] == 'false'
    assert robot_launch.configure_map_mode(context) == []


def test_saved_map_defaults(robot_launch, tmp_path, monkeypatch):
    """A map enables localization/navigation and expands a quoted home path."""
    map_path = tmp_path / 'my_map.yaml'
    map_path.touch()
    monkeypatch.setenv('HOME', str(tmp_path))
    context = launch_context(robot_launch, map='~/my_map.yaml')
    assert context.launch_configurations['mapping'] == 'false'
    assert context.launch_configurations['reactive'] == 'false'
    assert context.launch_configurations['nav2'] == 'true'
    assert context.launch_configurations['rviz'] == 'true'
    assert context.launch_configurations['goal_xy_tolerance'] == '0.4'
    for action in robot_launch.configure_map_mode(context):
        action.execute(context)
    assert context.launch_configurations['map'] == str(map_path)


def test_saved_map_without_nav2_is_stationary(robot_launch, tmp_path):
    """Disabling navigation must not re-enable reactive driving on a map."""
    map_path = tmp_path / 'my_map.yaml'
    map_path.touch()
    context = launch_context(robot_launch, map=str(map_path), nav2='false')
    assert context.launch_configurations['reactive'] == 'false'
    assert context.launch_configurations['mapping'] == 'false'
    robot_launch.configure_map_mode(context)


def test_saved_map_can_enable_reactive_roaming(robot_launch, tmp_path):
    """Allow reactive driving between Nav2 goals when explicitly requested."""
    map_path = tmp_path / 'my_map.yaml'
    map_path.touch()
    context = launch_context(robot_launch, map=str(map_path), reactive='true')
    for action in robot_launch.configure_map_mode(context):
        action.execute(context)
    assert context.launch_configurations['map'] == str(map_path)
    assert context.launch_configurations['reactive'] == 'true'


@pytest.mark.parametrize('reactive, expected', [('false', False), ('true', True)])
def test_brain_receives_boolean_reactive_parameter(robot_launch, tmp_path, reactive, expected):
    """Check the actual brain parameters rather than only launch argument strings."""
    map_path = tmp_path / 'my_map.yaml'
    map_path.touch()
    context = launch_context(robot_launch, map=str(map_path), reactive=reactive)
    group = next(action for action in robot_launch.generate_launch_description().entities
                 if isinstance(action, GroupAction) and any(
                     isinstance(child, TimerAction) for child in action.get_sub_entities()))
    timer = next(child for child in group.get_sub_entities() if isinstance(child, TimerAction))
    brain = timer._TimerAction__actions[0]
    parameters = evaluate_parameters(context, brain._Node__parameters)[0]
    assert parameters['autonomous_enabled'] is expected
    assert parameters['require_localization'] is True


@pytest.mark.parametrize('tolerance', ['0.4', '0.55'])
def test_nav2_uses_distinct_collision_filtered_output(robot_launch, tmp_path, tolerance):
    """Preserve collision routing and configure position-only goal checking."""
    params_file = tmp_path / 'nav2.yaml'
    params_file.write_text(yaml.safe_dump({
        'collision_monitor': {'ros__parameters': {
            'cmd_vel_in_topic': 'cmd_vel_smoothed',
            'cmd_vel_out_topic': 'cmd_vel',
            'source_timeout': 1.0,
        }},
        'controller_server': {'ros__parameters': {
            'general_goal_checker': {
                'plugin': 'nav2_controller::SimpleGoalChecker',
                'xy_goal_tolerance': 0.25,
                'yaw_goal_tolerance': 0.25,
            },
            'FollowPath': {
                'plugin': 'nav2_mppi_controller::MPPIController',
                'vx_min': -0.35,
            },
        }},
    }))
    context = launch_context(robot_launch, params_file=str(params_file),
                             goal_xy_tolerance=tolerance)
    group = next(action for action in robot_launch.generate_launch_description().entities
                 if isinstance(action, GroupAction) and any(
                     isinstance(child, IncludeLaunchDescription)
                     for child in action.get_sub_entities()))
    include = next(child for child in group.get_sub_entities()
                   if isinstance(child, IncludeLaunchDescription))
    rewritten = dict(include.launch_arguments)['params_file']
    rewritten_path = Path(rewritten.perform(context))
    try:
        config = yaml.safe_load(rewritten_path.read_text())
        params = config['collision_monitor']['ros__parameters']
        assert params['cmd_vel_in_topic'] == 'cmd_vel_smoothed'
        assert params['cmd_vel_out_topic'] == '/cmd_vel_nav_filtered'
        assert params['source_timeout'] == 1.0
        checker = config['controller_server']['ros__parameters']['general_goal_checker']
        assert checker['plugin'] == 'nav2_controller::PositionGoalChecker'
        assert checker['xy_goal_tolerance'] == float(tolerance)
        assert checker['yaw_goal_tolerance'] == 0.25
        assert config['controller_server']['ros__parameters']['FollowPath']['vx_min'] == 0.0
    finally:
        rewritten_path.unlink()


def test_vision_launch_passes_waypoint_file(tmp_path):
    launch_path = Path(__file__).parents[2] / 'computer_vision' / 'launch' / 'vision.launch.py'
    spec = importlib.util.spec_from_file_location('vision_launch', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    waypoint_path = str(tmp_path / 'my_map.waypoints.yaml')
    context.launch_configurations['waypoints_file'] = waypoint_path
    manager = next(action for action in module.generate_launch_description().entities
                   if isinstance(action, LaunchNode) and action.node_executable == 'context_manager')
    assert evaluate_parameters(context, manager._Node__parameters)[0]['waypoints_file'] == waypoint_path


def test_shell_shortcuts_default_idle_and_allow_opt_in():
    script = Path(__file__).parents[3] / 'setup_project.bash'
    result = subprocess.run(
        ['bash', '-c', 'source "$1"; pjws() { :; }; '
         'ros2() { printf "%s\\n" "$*"; }; '
         'pjmap --no-nlp; pjmap --no-nlp reactive:=true; pjteleop',
         'bash', str(script)], check=True, text=True, capture_output=True)
    default, reactive, teleop = result.stdout.splitlines()
    assert 'project2_robotlaunch.py' in default
    assert 'reactive:=false' in default
    assert reactive.endswith('reactive:=false reactive:=true')
    assert '-p stamped:=true -r cmd_vel:=/keyboard_input' in teleop


def test_pjmap_starts_chat_and_cleans_up_launch(tmp_path):
    script = Path(__file__).parents[3] / 'setup_project.bash'
    ros2 = tmp_path / 'ros2'
    ros2.write_text('''#!/usr/bin/env python3
import os
from pathlib import Path
import signal
import subprocess
import sys

workspace = Path(os.environ['CVMAP_WORKSPACE'])
if sys.argv[1] == 'launch':
    child_script = """import signal, sys
from pathlib import Path
def stop(signum, frame):
    Path(sys.argv[2]).write_text('stopped')
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
Path(sys.argv[1]).write_text('ready')
signal.pause()
"""
    subprocess.Popen([sys.executable, '-c', child_script,
                      str(workspace / 'child.ready'), str(workspace / 'child.stopped')])
    while not (workspace / 'child.ready').exists():
        pass
    print(' '.join(sys.argv[1:]), flush=True)
    (workspace / 'launch.pid').write_text(str(os.getpid()))
    signal.pause()
else:
    while not (workspace / 'launch.pid').exists():
        pass
    print(' '.join(sys.argv[1:]), os.environ['FASTDDS_BUILTIN_TRANSPORTS'])
    if sys.stdin.readline().strip() != 'quit':
        sys.exit(1)
''')
    ros2.chmod(0o755)
    command = '''
source "$1"
test_workspace="$2"
pjws() { export CVMAP_WORKSPACE="$test_workspace"; }
export PATH="$test_workspace:$PATH"
pjmap rviz:=false || exit $?
launch_pid=$(<"$2/launch.pid")
if kill -0 "$launch_pid" 2>/dev/null; then exit 1; fi
'''
    result = subprocess.run(['bash', '-c', command, 'bash', str(script), str(tmp_path)],
                            check=True, text=True, input='quit\n', capture_output=True, timeout=10)
    assert result.stdout.strip() == 'run nlp_pckg nlp_node UDPv4'
    deadline = time.monotonic() + 5
    while not (tmp_path / 'child.stopped').exists() and time.monotonic() < deadline:
        pass
    assert (tmp_path / 'child.stopped').read_text() == 'stopped'
    launch_log = (tmp_path / 'log' / 'pjmap_latest.log').read_text()
    assert 'launch reactive_navigation project2_robotlaunch.py' in launch_log
    assert f'map:={tmp_path}/my_map.yaml reactive:=false rviz:=false' in launch_log


@pytest.mark.parametrize('received_signal', [signal.SIGINT, signal.SIGTERM])
def test_pjmap_cleans_up_on_signal(tmp_path, received_signal):
    script = Path(__file__).parents[3] / 'setup_project.bash'
    ros2 = tmp_path / 'ros2'
    ros2.write_text('''#!/usr/bin/env python3
import os
from pathlib import Path
import signal
import sys

workspace = Path(os.environ['CVMAP_WORKSPACE'])
if sys.argv[1] == 'launch':
    (workspace / 'launch.pid').write_text(str(os.getpid()))
else:
    while not (workspace / 'launch.pid').exists():
        pass
    print('ready', flush=True)
signal.pause()
''')
    ros2.chmod(0o755)
    command = '''
source "$1"
test_workspace="$2"
pjws() { export CVMAP_WORKSPACE="$test_workspace"; printf '%s' "$BASHPID" > "$test_workspace/wrapper.pid"; }
export PATH="$test_workspace:$PATH"
pjmap
'''
    process = subprocess.Popen(['bash', '-c', command, 'bash', str(script), str(tmp_path)],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               text=True, start_new_session=True)
    try:
        assert select.select([process.stdout], [], [], 10)[0]
        assert process.stdout.readline().strip() == 'ready'
        launch_pid = int((tmp_path / 'launch.pid').read_text())
        os.kill(int((tmp_path / 'wrapper.pid').read_text()), received_signal)
        process.communicate(timeout=10)
        with pytest.raises(ProcessLookupError):
            os.kill(launch_pid, 0)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate(timeout=10)


@pytest.mark.parametrize('enabled', ['true', 'false'])
def test_dds_transport_override(robot_launch, enabled):
    """Use UDP-only transport unless the operator opts out."""
    context = launch_context(robot_launch, dds_udp_only=enabled)
    context.environment['FASTDDS_BUILTIN_TRANSPORTS'] = 'DEFAULT'
    for action in robot_launch.generate_launch_description().entities:
        if isinstance(action, SetEnvironmentVariable):
            action.visit(context)
    expected = 'UDPv4' if enabled == 'true' else 'DEFAULT'
    assert context.environment['FASTDDS_BUILTIN_TRANSPORTS'] == expected


def test_launch_disables_super_client_for_application_nodes(robot_launch):
    """Keep the ROS CLI daemon's super-client setting out of application nodes."""
    context = launch_context(robot_launch)
    context.environment['ROS_SUPER_CLIENT'] = 'True'
    for action in robot_launch.generate_launch_description().entities:
        if isinstance(action, SetEnvironmentVariable):
            action.visit(context)
    assert context.environment['ROS_SUPER_CLIENT'] == 'False'


@pytest.mark.parametrize('ollama_running', [True, False])
@pytest.mark.parametrize('exit_mode', ['quit', 'sigint', 'sigterm', 'sighup', 'vision_failure'])
def test_unified_setup_starts_and_cleans_up_all_components(tmp_path, ollama_running, exit_mode):
    workspace = tmp_path / 'workspace with spaces'
    workspace.mkdir()
    original = Path(__file__).parents[3] / 'setup_robot.sh'
    script = workspace / 'setup_robot.sh'
    script.write_text(original.read_text())
    (workspace / 'setup_local_nav2.bash').write_text(':\n')
    (workspace / '.robot_install').mkdir()
    (workspace / '.robot_install' / 'setup.bash').write_text(
        'export PYTHONPATH="/build/overlay:$PYTHONPATH"\n')
    ros_setup = workspace / 'ros setup.bash'
    ros_setup.write_text('export PYTHONPATH=/ros/shared\n')
    binary_dir = tmp_path / 'bin'
    binary_dir.mkdir()

    def executable(path, content):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
        path.chmod(0o755)

    executable(binary_dir / 'robot-setup.sh', '''#!/usr/bin/env bash
read -r robot_name
printf '%s\n' 'export ROS_DOMAIN_ID=3' 'export ROS_DISCOVERY_SERVER=";;;127.0.0.1:11811;"'
''')
    executable(binary_dir / 'colcon', '''#!/usr/bin/env python3
import json, os, sys
with open(os.path.join(os.environ['MOCK_WORKSPACE'], 'calls.jsonl'), 'a') as stream:
    stream.write(json.dumps({'program': 'colcon', 'args': sys.argv[1:]}) + '\\n')
''')
    executable(binary_dir / 'curl', '''#!/usr/bin/env python3
import json, os, pathlib, sys
workspace = pathlib.Path(os.environ['MOCK_WORKSPACE'])
if os.environ['MOCK_OLLAMA_RUNNING'] == '1' or (workspace / 'ollama.ready').exists():
    print(json.dumps({'models': [{'name': 'llama3.2:3b'}]}))
else:
    sys.exit(7)
''')
    executable(binary_dir / 'ollama', '''#!/usr/bin/env python3
import os, pathlib, signal, sys
workspace = pathlib.Path(os.environ['MOCK_WORKSPACE'])
def stop(signum, frame):
    (workspace / 'ollama.stopped').write_text('stopped')
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
(workspace / 'ollama.ready').write_text('ready')
signal.pause()
''')
    executable(binary_dir / 'ros2', '''#!/usr/bin/env python3
import json, os, pathlib, signal, sys, time
workspace = pathlib.Path(os.environ['MOCK_WORKSPACE'])
args = sys.argv[1:]
with (workspace / 'calls.jsonl').open('a') as stream:
    stream.write(json.dumps({'program': 'ros2', 'args': args,
        'pythonpath': os.environ.get('PYTHONPATH'), 'domain': os.environ.get('ROS_DOMAIN_ID'),
        'discovery': os.environ.get('ROS_DISCOVERY_SERVER'),
        'super_client': os.environ.get('ROS_SUPER_CLIENT'),
        'transport': os.environ.get('FASTDDS_BUILTIN_TRANSPORTS'),
        'discovery_range': os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')}) + '\\n')
if args[0] == 'daemon':
    sys.exit(0)
if args[0] == 'launch':
    kind = 'navigation' if args[1] == 'reactive_navigation' else 'vision'
    if kind == 'vision' and os.environ['MOCK_EXIT_MODE'] == 'vision_failure':
        while not (workspace / 'navigation.ready').exists():
            pass
        sys.exit(42)
    def stop(signum, frame):
        (workspace / (kind + '.stopped')).write_text('stopped')
        sys.exit(0)
    signal.signal(signal.SIGTERM, stop)
    (workspace / (kind + '.ready')).write_text('ready')
    signal.pause()
else:
    sys.exit(1)
''')
    for package in ('nlp_pckg', 'computer_vision'):
        executable(workspace / 'src' / package / '.venv' / 'bin' / 'python', '''#!/usr/bin/env python3
import json, os, pathlib, signal, sys, time
workspace = pathlib.Path(os.environ['MOCK_WORKSPACE'])
if sys.argv[1:3] == ['-m', 'nlp_pckg.main']:
    with (workspace / 'calls.jsonl').open('a') as stream:
        stream.write(json.dumps({'program': 'nlp_python', 'args': sys.argv[1:],
            'pythonpath': os.environ.get('PYTHONPATH'), 'domain': os.environ.get('ROS_DOMAIN_ID'),
            'discovery': os.environ.get('ROS_DISCOVERY_SERVER'),
            'super_client': os.environ.get('ROS_SUPER_CLIENT'),
            'transport': os.environ.get('FASTDDS_BUILTIN_TRANSPORTS'),
            'discovery_range': os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')}) + '\\n')
    deadline = time.monotonic() + 8
    required = ('navigation',) if os.environ['MOCK_EXIT_MODE'] == 'vision_failure' else ('navigation', 'vision')
    while not all((workspace / (kind + '.ready')).exists() for kind in required):
        if time.monotonic() >= deadline:
            sys.exit(1)
    (workspace / 'chat.ready').write_text('ready')
    print('chat ready', flush=True)
    if os.environ['MOCK_EXIT_MODE'] != 'quit':
        signal.pause()
    sys.exit(0 if sys.stdin.readline().strip() == 'quit' else 1)
expression = sys.argv[2] if len(sys.argv) > 2 and sys.argv[1] == '-c' else ''
if 'sysconfig' in expression:
    print(pathlib.Path(sys.argv[0]).parent.parent / 'lib' / 'site-packages')
elif 'json.load' in expression:
    sys.exit(not any(model.get('name') == 'llama3.2:3b' for model in json.load(sys.stdin).get('models', [])))
''')
    environment = dict(os.environ, PATH=f'{binary_dir}:{os.environ["PATH"]}',
                       CVMAP_ROS_SETUP=str(ros_setup), MOCK_WORKSPACE=str(workspace),
                       MOCK_OLLAMA_RUNNING='1' if ollama_running else '0',
                       MOCK_EXIT_MODE=exit_mode,
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                       OLLAMA_BIN=str(binary_dir / 'ollama'), XDG_RUNTIME_DIR=str(tmp_path))
    environment.pop('OLLAMA_HOST', None)
    process = subprocess.Popen(['bash', str(script), 'rviz:=false'], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, text=True, env=environment, cwd=tmp_path,
                               start_new_session=True)
    try:
        if exit_mode in ('sigint', 'sigterm', 'sighup'):
            process.stdin.write('testudo\n')
            process.stdin.flush()
            deadline = time.monotonic() + 10
            while not (workspace / 'chat.ready').exists() and time.monotonic() < deadline:
                assert process.poll() is None
            assert (workspace / 'chat.ready').exists()
            received_signal = {'sigint': signal.SIGINT, 'sigterm': signal.SIGTERM,
                               'sighup': signal.SIGHUP}[exit_mode]
            os.kill(process.pid, received_signal)
            output, error = process.communicate(timeout=20)
        else:
            output, error = process.communicate(input='testudo\nquit\n', timeout=20)
        if exit_mode == 'quit':
            assert process.returncode == 0, error
            assert 'chat ready' in output
        elif exit_mode == 'vision_failure':
            assert process.returncode == 1
            assert 'Computer vision stopped' in error
        else:
            assert process.returncode == {'sigint': 130, 'sigterm': 143, 'sighup': 129}[exit_mode], error
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate(timeout=10)
    calls = [json.loads(line) for line in (workspace / 'calls.jsonl').read_text().splitlines()]
    launches = [call for call in calls if call['program'] == 'ros2' and call['args'][0] == 'launch']
    assert len(launches) == 2
    navigation = next(call for call in launches if call['args'][1] == 'reactive_navigation')
    vision = next(call for call in launches if call['args'][1] == 'computer_vision')
    chat = next(call for call in calls if call['program'] == 'nlp_python')
    assert chat['args'] == ['-m', 'nlp_pckg.main']
    assert f'map:={workspace}/my_map.yaml' in navigation['args']
    assert 'reactive:=false' in navigation['args']
    assert 'rviz:=false' in navigation['args']
    assert f'waypoints_file:={workspace}/my_map.waypoints.yaml' in vision['args']
    assert vision['pythonpath'].startswith(str(workspace / 'src/computer_vision/.venv'))
    assert chat['pythonpath'].startswith(str(workspace / 'src/nlp_pckg/.venv'))
    for call in (navigation, vision, chat):
        assert call['domain'] == '3'
        assert call['discovery'] == ';;;127.0.0.1:11811;'
        assert call['super_client'] == 'False'
        assert call['transport'] == 'UDPv4'
        assert call['discovery_range'] == 'SUBNET'
    assert (workspace / 'navigation.stopped').exists()
    assert (workspace / 'vision.stopped').exists() is (exit_mode != 'vision_failure')
    assert (workspace / 'ollama.stopped').exists() is not ollama_running


def test_unified_setup_rejects_existing_navigation_node(tmp_path):
    workspace = tmp_path / 'workspace'
    workspace.mkdir()
    script = workspace / 'setup_robot.sh'
    script.write_text((Path(__file__).parents[3] / 'setup_robot.sh').read_text())
    ros_setup = workspace / 'ros.bash'
    ros_setup.write_text(':\n')
    binary_dir = tmp_path / 'bin'
    binary_dir.mkdir()
    helper = binary_dir / 'robot-setup.sh'
    helper.write_text('''#!/usr/bin/env bash
read -r robot_name
printf '%s\n' 'export ROS_DOMAIN_ID=3' 'export ROS_DISCOVERY_SERVER=";;;127.0.0.1:11811;"'
''')
    helper.chmod(0o755)
    existing_node = tmp_path / 'other workspace' / 'install' / 'reactive_navigation' / 'lib' / 'reactive_navigation' / 'robot_brain'
    existing_node.parent.mkdir(parents=True)
    existing_node.write_text('import signal\nprint("ready", flush=True)\nsignal.pause()\n')
    existing = subprocess.Popen([sys.executable, str(existing_node)], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True,
                                env=dict(os.environ, ROS_DOMAIN_ID='3'))
    try:
        assert select.select([existing.stdout], [], [], 5)[0]
        assert existing.stdout.readline().strip() == 'ready'
        environment = dict(os.environ, PATH=f'{binary_dir}:{os.environ["PATH"]}',
                           CVMAP_ROS_SETUP=str(ros_setup), XDG_RUNTIME_DIR=str(tmp_path))
        result = subprocess.run(['bash', str(script)], input='testudo\n', text=True,
                                capture_output=True, env=environment, timeout=10)
        assert result.returncode == 1
        assert 'A navigation node is already running' in result.stderr
        assert existing.poll() is None
    finally:
        existing.terminate()
        existing.communicate(timeout=5)


def test_unified_packages_build_in_workspace_with_spaces(tmp_path):
        original = Path(__file__).parents[3]
        workspace = tmp_path / 'another workspace'
        workspace.mkdir()
        shutil.copytree(original / 'src', workspace / 'src',
                                        ignore=shutil.ignore_patterns('.venv', '__pycache__', '.pytest_cache'))
        (workspace / 'yolov8s.pt').symlink_to(original / 'yolov8s.pt')
        command = '''
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --build-base "$PWD/.robot_build" \
    --install-base "$PWD/.robot_install" \
    --packages-select reactive_navigation computer_vision nlp_pckg
source "$PWD/.robot_install/setup.bash"
/usr/bin/python3 -c 'from importlib.metadata import distribution; import reactive_navigation.robot_brain; assert distribution("reactive-navigation")'
ros2 launch computer_vision vision.launch.py --show-args
'''
        result = subprocess.run(['bash', '-e', '-c', command], cwd=workspace, text=True,
                                                        capture_output=True, timeout=120)
        assert result.returncode == 0, result.stdout + result.stderr
        assert 'waypoints_file' in result.stdout


@pytest.mark.parametrize('overrides, message', [
    ({'map': '/missing/map.yaml'}, 'Map YAML does not exist'),
    ({'map': '/some/map.yaml', 'mapping': 'true'}, 'mapping:=false'),
    ({'nav2': 'true'}, 'requires a saved map'),
])
def test_invalid_map_modes(robot_launch, overrides, message):
    """Reject missing files and conflicting localization or motor control."""
    context = launch_context(robot_launch, **overrides)
    with pytest.raises(ValueError, match=message):
        robot_launch.configure_map_mode(context)


@pytest.mark.parametrize('tolerance', ['0', '-0.1', 'nan', 'inf', 'invalid'])
def test_invalid_goal_tolerance(robot_launch, tmp_path, tolerance):
    """Reject nonpositive and invalid tolerances before starting Nav2."""
    map_path = tmp_path / 'my_map.yaml'
    map_path.touch()
    context = launch_context(robot_launch, map=str(map_path), goal_xy_tolerance=tolerance)
    with pytest.raises(ValueError, match='goal_xy_tolerance'):
        robot_launch.configure_map_mode(context)
