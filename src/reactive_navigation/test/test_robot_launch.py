"""Tests for saved-map launch defaults and command ownership."""

import importlib.util
from pathlib import Path
import subprocess

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
    TimerAction,
)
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


def test_shell_shortcuts_default_idle_and_allow_opt_in():
    script = Path(__file__).parents[3] / 'setup_project.bash'
    result = subprocess.run(
        ['bash', '-c', 'source "$1"; pjws() { :; }; '
         'ros2() { printf "%s\\n" "$*"; }; pjmap; pjmap reactive:=true; pjteleop',
         'bash', str(script)], check=True, text=True, capture_output=True)
    default, reactive, teleop = result.stdout.splitlines()
    assert 'project2_robotlaunch.py' in default
    assert 'reactive:=false' in default
    assert reactive.endswith('reactive:=false reactive:=true')
    assert '-p stamped:=true -r cmd_vel:=/keyboard_input' in teleop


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
