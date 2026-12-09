"""Tests for map-specific named waypoints and navigation goals."""

from concurrent.futures import Future
from inspect import signature
import json
import math
import subprocess
import time
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.clock import ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from reactive_navigation import tour_guide_node
from reactive_navigation.tour_coordinator import resolve_name, TOUR_POIS, TourCoordinator
from reactive_navigation.tour_guide_node import TourGuide, waypoint_goal, WaypointStore
from reactive_navigation.tour_terminal import TourTerminal
from std_msgs.msg import Int32, String
from tf2_ros import TransformException
import yaml


@pytest.fixture
def map_path(tmp_path):
    """Provide a saved-map path without modifying the real map."""
    path = tmp_path / 'test_map.yaml'
    path.write_text('image: test_map.pgm\n')
    return path


def test_waypoint_round_trip(map_path):
    """Preserve position, heading, and previous locations across invocations."""
    original_map = map_path.read_text()
    store = WaypointStore(map_path)
    store.save('entrance', {'x': 1.2, 'y': -0.5, 'yaw': math.pi / 2})
    store = WaypointStore(map_path)
    store.save('desk', {'x': 2.0, 'y': 3.0, 'yaw': 0.0})
    reloaded = WaypointStore(map_path)
    assert reloaded.get('entrance') == {'x': 1.2, 'y': -0.5, 'yaw': math.pi / 2}
    assert reloaded.get('desk') == {'x': 2.0, 'y': 3.0, 'yaw': 0.0}
    assert map_path.read_text() == original_map
    assert store.path == map_path.with_suffix('.waypoints.yaml')


def test_waypoint_map_reference_survives_workspace_move(map_path, tmp_path):
    store = WaypointStore(map_path)
    store.save('entrance', {'x': 1.0, 'y': 2.0, 'yaw': 0.0})
    assert yaml.safe_load(store.path.read_text())['map'] == map_path.name
    new_workspace = tmp_path / 'new workspace'
    new_workspace.mkdir()
    new_map = new_workspace / map_path.name
    new_map.write_text(map_path.read_text())
    new_map.with_suffix('.waypoints.yaml').write_text(store.path.read_text())
    assert WaypointStore(new_map).get('entrance') == {'x': 1.0, 'y': 2.0, 'yaw': 0.0}


def test_waypoint_overwrite_requires_permission(map_path):
    """Prevent accidental replacement of a previously recorded location."""
    store = WaypointStore(map_path)
    pose = {'x': 0.0, 'y': 1.0, 'yaw': 0.0}
    store.save('desk', pose)
    with pytest.raises(ValueError, match='--overwrite'):
        store.save('desk', {'x': 2.0, 'y': 1.0, 'yaw': 0.0})
    assert WaypointStore(map_path).get('desk') == pose
    store.save('desk', {'x': 2.0, 'y': 1.0, 'yaw': 0.0}, overwrite=True)
    assert WaypointStore(map_path).get('desk')['x'] == 2.0


@pytest.mark.parametrize('pose', [
    {'x': float('nan'), 'y': 0.0, 'yaw': 0.0},
    {'x': 0.0, 'y': float('inf'), 'yaw': 0.0},
    {'x': True, 'y': 0.0, 'yaw': 0.0},
    {'x': 0.0, 'y': 0.0},
])
def test_invalid_waypoint_pose(map_path, pose):
    """Reject malformed or nonfinite locations before writing a file."""
    store = WaypointStore(map_path)
    with pytest.raises(ValueError):
        store.save('desk', pose)
    assert not store.path.exists()


@pytest.mark.parametrize('recorded_map', ['/another/map.yaml', 'other_map.yaml', None])
def test_wrong_map_is_rejected(map_path, recorded_map):
    """Do not silently use locations recorded in a different map frame."""
    store = WaypointStore(map_path)
    store.path.write_text(yaml.safe_dump({
        'map': recorded_map, 'frame_id': 'map', 'locations': {},
    }))
    with pytest.raises(ValueError, match='different map'):
        WaypointStore(map_path)


def test_unknown_location(map_path):
    """Fail clearly for a name that has not been saved."""
    with pytest.raises(ValueError, match='Unknown location'):
        WaypointStore(map_path).get('missing')


def test_waypoint_goal_preserves_heading():
    """Use map coordinates and a normalized yaw quaternion for Nav2."""
    goal = waypoint_goal({'x': 1.0, 'y': -2.0, 'yaw': math.pi / 2})
    assert goal.header.frame_id == 'map'
    assert goal.pose.position.x == 1.0
    assert goal.pose.position.y == -2.0
    assert goal.pose.orientation.z == pytest.approx(math.sqrt(0.5))
    assert goal.pose.orientation.w == pytest.approx(math.sqrt(0.5))


@pytest.mark.parametrize('status', [
    GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED,
])
def test_navigation_completion_status(monkeypatch, status):
    """Only report arrival when Nav2 actually reports success."""
    node = Mock()
    monkeypatch.setattr(TourGuide, 'current_pose', Mock(return_value={
        'x': 0.0, 'y': 0.0, 'yaw': 0.0,
    }))
    node.navigator.wait_for_server.return_value = True
    node.navigator.send_goal_async.return_value.done.return_value = True
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time().to_msg()
    handle = node.navigator.send_goal_async.return_value.result.return_value
    handle.accepted = True
    handle.get_result_async.return_value.done.return_value = True
    handle.get_result_async.return_value.result.return_value.status = status
    monkeypatch.setattr(tour_guide_node.rclpy, 'spin_until_future_complete', Mock())
    pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.0}
    if status == GoalStatus.STATUS_SUCCEEDED:
        TourGuide.navigate(node, 'desk', pose, 1.0)
        assert 'Arrived' in node.get_logger.return_value.info.call_args.args[0]
    else:
        with pytest.raises(RuntimeError, match='did not succeed'):
            TourGuide.navigate(node, 'desk', pose, 1.0)
    sent = node.navigator.send_goal_async.call_args.args[0]
    assert sent.pose.header.frame_id == 'map'
    assert sent.pose.pose.position.x == 1.0


def test_navigation_rejection(monkeypatch):
    """Rejected goals must not be reported as successful navigation."""
    node = Mock()
    node.navigator.wait_for_server.return_value = True
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time().to_msg()
    node.navigator.send_goal_async.return_value.done.return_value = True
    node.navigator.send_goal_async.return_value.result.return_value.accepted = False
    monkeypatch.setattr(TourGuide, 'current_pose', Mock(return_value={
        'x': 0.0, 'y': 0.0, 'yaw': 0.0,
    }))
    monkeypatch.setattr(tour_guide_node.rclpy, 'spin_until_future_complete', Mock())
    with pytest.raises(RuntimeError, match='rejected'):
        TourGuide.navigate(node, 'desk', {'x': 1.0, 'y': 2.0, 'yaw': 0.0}, 1.0)


def test_current_pose_and_staleness(monkeypatch):
    """Save the map-frame robot pose, but refuse stale transforms."""
    node = Mock()
    node.base_frame = 'base_link'
    transform = TransformStamped()
    transform.header.stamp = Time(seconds=100).to_msg()
    transform.transform.translation.x = 1.0
    transform.transform.translation.y = -2.0
    transform.transform.rotation.z = math.sin(math.pi / 4)
    transform.transform.rotation.w = math.cos(math.pi / 4)
    node.tf_buffer.lookup_transform.return_value = transform
    node.get_clock.return_value.now.return_value = Time(seconds=101, clock_type=ClockType.ROS_TIME)
    monkeypatch.setattr(tour_guide_node.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(tour_guide_node.rclpy, 'spin_once', Mock())
    pose = TourGuide.current_pose(node, 1.0)
    assert pose == pytest.approx({'x': 1.0, 'y': -2.0, 'yaw': math.pi / 2})
    node.get_clock.return_value.now.return_value = Time(seconds=110, clock_type=ClockType.ROS_TIME)
    ticks = iter([0.0, 0.0, 2.0])
    monkeypatch.setattr(tour_guide_node.time, 'monotonic', lambda: next(ticks))
    with pytest.raises(RuntimeError, match='stale'):
        TourGuide.current_pose(node, 1.0)


def test_cancel_only_own_goal(monkeypatch):
    """Cancel the accepted goal handle rather than all Nav2 goals."""
    node = Mock()
    node.goal_future = Mock()
    node.goal_handle.accepted = True
    future = node.goal_handle.cancel_goal_async.return_value
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(goals_canceling=[object()])
    monkeypatch.setattr(tour_guide_node.rclpy, 'spin_until_future_complete', Mock())
    TourGuide.cancel_navigation(node)
    node.goal_handle.cancel_goal_async.assert_called_once()
    assert 'accepted' in node.get_logger.return_value.info.call_args.args[0]


def test_list_is_offline(map_path, capsys):
    """List saved locations without initializing ROS or requiring Nav2."""
    WaypointStore(map_path).save('desk', {'x': 1.0, 'y': 2.0, 'yaw': 0.0})
    assert tour_guide_node.main(['--map', str(map_path), 'list']) == 0
    assert 'desk: x=1.000, y=2.000' in capsys.readouterr().out


@pytest.fixture
def coordinator(map_path):
    """Use a real coordinator with a controllable Nav2 client."""
    store = WaypointStore(map_path)
    for index, name in enumerate(TOUR_POIS):
        store.save(name, {'x': float(index * 10), 'y': 0.0, 'yaw': 0.0})
    store.save('Other Place', {'x': 100.0, 'y': 0.0, 'yaw': 0.0})
    rclpy.init()
    node = TourCoordinator()
    node.map_path = str(map_path)
    node.navigator = Mock()
    node.navigator.server_is_ready.return_value = True
    node.current_position = Mock(return_value=(18.0, 0.0))
    node.navigator.send_goal_async.side_effect = lambda goal: Future()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def issue(node, command):
    message = String()
    message.data = command
    node.command(message)


def finish_goal(node, status=GoalStatus.STATUS_SUCCEEDED):
    result = Future()
    result.set_result(SimpleNamespace(status=status))
    node.goal_result(result)


def test_nearest_tour_progress_and_completion(coordinator):
    node = coordinator
    issue(node, 'give tour')
    assert node.destination == TOUR_POIS[2]
    assert len(node.remaining) == 4
    finish_goal(node)
    assert node.state == 'arrived'
    assert node.visited == [TOUR_POIS[2]]
    assert TOUR_POIS[2] not in node.remaining
    node.current_position.return_value = (20.0, 0.0)
    issue(node, 'continue tour')
    assert node.destination == TOUR_POIS[1]
    finish_goal(node, GoalStatus.STATUS_ABORTED)
    assert TOUR_POIS[1] in node.remaining
    for position, expected in [(29, TOUR_POIS[3]), (11, TOUR_POIS[1]), (0, TOUR_POIS[0])]:
        node.current_position.return_value = (position, 0.0)
        issue(node, 'continue tour')
        assert node.destination == expected
        finish_goal(node)
    assert node.state == 'tour_complete'
    assert not node.tour_active
    assert node.remaining == []
    assert len(node.visited) == 4
    issue(node, 'continue tour')
    assert 'No tour is active' in node.error


def test_correlated_command_statuses(coordinator):
    node = coordinator
    messages = []
    node.status_pub.publish = lambda message: messages.append(json.loads(message.data))
    issue(node, json.dumps({'command': 'give tour', 'request_id': 'first'}))
    assert messages[-1]['request_id'] == 'first'
    issue(node, json.dumps({'command': 'continue tour', 'request_id': 'busy'}))
    assert messages[-1]['request_id'] == 'busy'
    assert 'already active' in messages[-1]['error']
    finish_goal(node)
    assert messages[-1]['request_id'] == 'first'
    assert messages[-1]['state'] == 'arrived'


def test_terminal_reports_matching_status_once(coordinator, capsys):
    terminal = TourTerminal('give tour')
    try:
        status = {'request_id': 'another', 'state': 'arrived', 'destination': 'Other Place'}
        terminal.status(String(data=json.dumps(status)))
        assert not terminal.finished
        status.update(request_id=terminal.request_id, state='navigating', destination='Bathroom')
        terminal.status(String(data=json.dumps(status)))
        terminal.status(String(data=json.dumps(status)))
        status.update(state='arrived', remaining=['Dr_Hougens_office'])
        terminal.status(String(data=json.dumps(status)))
        terminal.status(String(data=json.dumps(status)))
        assert terminal.finished and terminal.exit_code == 0
        output = capsys.readouterr().out
        assert output.count('Closest POI is: Bathroom, navigating to Bathroom') == 1
        assert output.count('Arrived at Bathroom') == 1
        assert 'Remaining stops: Dr_Hougens_office' in output
    finally:
        terminal.destroy_node()


def test_terminal_reports_errors_and_completion(coordinator, capsys):
    terminal = TourTerminal('continue tour')
    try:
        terminal.status(String(data=json.dumps({
            'request_id': terminal.request_id, 'state': 'idle', 'error': 'No tour is active',
        })))
        assert terminal.finished and terminal.exit_code == 1
        assert 'No tour is active' in capsys.readouterr().err
    finally:
        terminal.destroy_node()
    terminal = TourTerminal('continue tour')
    try:
        terminal.status(String(data=json.dumps({
            'request_id': terminal.request_id, 'state': 'tour_complete',
            'destination': 'Bathroom', 'remaining': [], 'error': None,
        })))
        assert terminal.finished and terminal.exit_code == 0
        output = capsys.readouterr().out
        assert 'Arrived at Bathroom' in output
        assert 'Tour complete.' in output
    finally:
        terminal.destroy_node()


def test_tour_rejects_busy_missing_localization_and_unknown(coordinator):
    node = coordinator
    issue(node, 'continue tour')
    assert 'No tour is active' in node.error
    issue(node, 'go nowhere')
    assert 'Unknown' in node.error
    node.current_position.side_effect = RuntimeError('Localization unavailable')
    issue(node, 'give tour')
    assert 'Localization unavailable' in node.error
    assert not node.tour_active
    node.current_position.side_effect = None
    issue(node, 'give tour')
    issue(node, 'continue tour')
    assert 'already active' in node.error
    assert node.navigator.send_goal_async.call_count == 1
    finish_goal(node, GoalStatus.STATUS_ABORTED)
    assert node.state == 'idle'
    assert len(node.remaining) == 4
    assert not node.visited
    issue(node, 'continue tour')
    assert node.state == 'navigating'


def test_direct_navigation_and_missing_pois(coordinator):
    node = coordinator
    issue(node, 'go other place')
    assert node.destination == 'Other Place'
    finish_goal(node)
    assert node.state == 'arrived'
    assert not node.tour_active
    store = WaypointStore(node.map_path)
    del store.locations[TOUR_POIS[0]]
    store.path.write_text(yaml.safe_dump({
        'map': str(store.map_path), 'frame_id': 'map', 'locations': store.locations,
    }))
    issue(node, 'give tour')
    assert 'Unknown' in node.error
    assert not node.tour_active


def test_direct_visit_preserves_active_tour(coordinator):
    node = coordinator
    issue(node, 'give tour')
    finish_goal(node)
    remaining = list(node.remaining)
    visited = list(node.visited)
    issue(node, 'go Other Place')
    finish_goal(node)
    assert node.tour_active
    assert node.remaining == remaining
    assert node.visited == visited
    issue(node, 'continue tour')
    assert node.destination in remaining


def test_mid_tour_detour_preserves_interrupted_stop(coordinator):
    node = coordinator
    issue(node, 'give tour')
    interrupted = node.destination
    remaining = list(node.remaining)
    handle = Mock()
    handle.accepted = True
    handle.get_result_async.return_value = Future()
    cancel_future = Future()
    handle.cancel_goal_async.return_value = cancel_future
    goal = Future()
    goal.set_result(handle)
    node.goal_response(goal)
    node.external_navigation_active = True
    issue(node, 'go nowhere')
    assert 'Unknown' in node.error
    handle.cancel_goal_async.assert_not_called()
    issue(node, json.dumps({'command': 'go Other Place', 'request_id': 'detour'}))
    handle.cancel_goal_async.assert_called_once()
    assert node.destination == interrupted
    cancel_future.set_result(SimpleNamespace(goals_canceling=[object()]))
    finish_goal(node, GoalStatus.STATUS_CANCELED)
    assert node.destination == 'Other Place'
    assert node.active_request_id == 'detour'
    assert node.remaining == remaining
    assert node.tour_active and not node.visited
    assert node.navigator.send_goal_async.call_count == 2
    finish_goal(node)
    node.external_navigation_active = False
    assert node.remaining == remaining
    issue(node, 'continue tour')
    assert node.destination == interrupted


def test_detour_before_goal_acceptance_and_user_cancel(coordinator):
    node = coordinator
    issue(node, 'give tour')
    issue(node, 'go Other Place')
    handle = Mock()
    handle.accepted = True
    handle.get_result_async.return_value = Future()
    handle.cancel_goal_async.return_value = Future()
    goal = Future()
    goal.set_result(handle)
    node.goal_response(goal)
    handle.cancel_goal_async.assert_called_once()
    issue(node, 'cancel')
    finish_goal(node, GoalStatus.STATUS_CANCELED)
    assert node.navigator.send_goal_async.call_count == 1
    assert node.tour_active and len(node.remaining) == 4


def test_rejected_detour_cancel_does_not_send_goal(coordinator):
    node = coordinator
    issue(node, 'give tour')
    node.goal_handle = Mock()
    cancel_future = Future()
    node.goal_handle.cancel_goal_async.return_value = cancel_future
    issue(node, 'go Other Place')
    cancel_future.set_result(SimpleNamespace(goals_canceling=[]))
    assert 'Cancellation failed' in node.error
    assert node.pending_detour is None
    assert not node.cancel_requested
    finish_goal(node, GoalStatus.STATUS_CANCELED)
    assert node.navigator.send_goal_async.call_count == 1


def test_detour_when_goal_finishes_before_cancel(coordinator):
    node = coordinator
    issue(node, 'give tour')
    completed = node.destination
    issue(node, 'go Other Place')
    finish_goal(node)
    assert completed in node.visited
    assert completed not in node.remaining
    assert node.destination == 'Other Place'
    assert node.navigator.send_goal_async.call_count == 2


def test_external_navigation_and_unavailable_server(coordinator):
    node = coordinator
    assert list(signature(node.command).parameters) == ['message']
    status = GoalStatusArray()
    status.status_list = [GoalStatus(status=GoalStatus.STATUS_EXECUTING)]
    node.nav_status(status)
    issue(node, 'give tour')
    assert 'already active' in node.error
    assert not node.tour_active
    issue(node, 'go Other Place')
    assert 'already active' in node.error
    status.status_list = [GoalStatus(status=GoalStatus.STATUS_SUCCEEDED)]
    node.nav_status(status)
    node.navigator.server_is_ready.return_value = False
    issue(node, 'give tour')
    assert 'unavailable' in node.error
    assert not node.tour_active
    node.navigator.send_goal_async.assert_not_called()


def test_coordinator_tf_unavailable_and_stale(coordinator):
    node = coordinator
    node.current_position = lambda: TourCoordinator.current_position(node)
    node.tf_buffer = Mock()
    node.tf_buffer.lookup_transform.side_effect = TransformException('missing')
    issue(node, 'give tour')
    assert 'Localization unavailable' in node.error
    node.tf_buffer.lookup_transform.side_effect = None
    transform = TransformStamped()
    transform.header.stamp = Time(seconds=1).to_msg()
    node.tf_buffer.lookup_transform.return_value = transform
    issue(node, 'give tour')
    assert 'stale' in node.error
    assert not node.tour_active


def test_goal_rejection_and_cancel_before_acceptance(coordinator):
    node = coordinator
    issue(node, 'give tour')
    issue(node, 'cancel')
    goal = Future()
    handle = Mock()
    handle.accepted = True
    handle.get_result_async.return_value = Future()
    cancel_future = Future()
    handle.cancel_goal_async.return_value = cancel_future
    goal.set_result(handle)
    node.goal_response(goal)
    handle.cancel_goal_async.assert_called_once()
    cancel_future.set_result(SimpleNamespace(goals_canceling=[object()]))
    finish_goal(node, GoalStatus.STATUS_CANCELED)
    assert node.state == 'idle'
    assert len(node.remaining) == 4
    issue(node, 'continue tour')
    rejected = Future()
    rejected.set_result(SimpleNamespace(accepted=False))
    node.goal_response(rejected)
    assert node.state == 'idle'
    assert 'rejected' in node.error
    assert len(node.remaining) == 4


def test_location_name_variants():
    locations = {name: {} for name in TOUR_POIS}
    assert resolve_name('conocophillips student lounge', locations) == TOUR_POIS[1]
    assert resolve_name('dr hougens office', locations) == TOUR_POIS[2]


def test_qa_readiness_requires_idle_brain(coordinator):
    from reactive_navigation.robot_state import State

    node = coordinator
    messages = []
    node.status_pub.publish = lambda message: messages.append(json.loads(message.data))
    issue(node, 'give tour')
    finish_goal(node)
    assert not messages[-1]['ready_for_qa']
    node.brain_status(Int32(data=State.IDLE.value))
    assert messages[-1]['ready_for_qa']
    node.brain_status(Int32(data=State.HUMAN_CONTROLLING.value))
    assert not messages[-1]['ready_for_qa']


def test_ros_topics_and_nav2_action(map_path):
    """Exercise the coordinator through ROS topics and a real action server."""
    store = WaypointStore(map_path)
    for index, name in enumerate(TOUR_POIS):
        store.save(name, {'x': float(index), 'y': 0.0, 'yaw': 0.0})
    rclpy.init()
    node = TourCoordinator()
    node.map_path = str(map_path)
    probe = Node('tour_integration_test')
    received = []
    publisher = probe.create_publisher(String, '/tour/command', 10)
    probe.create_subscription(
        String, '/tour/status', lambda message: received.append(json.loads(message.data)), 10)

    def execute(goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(probe, NavigateToPose, 'navigate_to_pose', execute)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.header.stamp = node.get_clock().now().to_msg()
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform(transform, 'test')
        deadline = time.monotonic() + 5.0
        while (not node.navigator.server_is_ready() or publisher.get_subscription_count() == 0):
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=0.1)
        message = String()
        message.data = 'give tour'
        publisher.publish(message)
        while not any(item['state'] == 'arrived' for item in received):
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=0.1)
        arrived = next(item for item in received if item['state'] == 'arrived')
        assert arrived['destination'] == TOUR_POIS[0]
        assert arrived['visited'] == [TOUR_POIS[0]]
        assert len(arrived['remaining']) == 3
        assert any(item['state'] == 'navigating' for item in received)
    finally:
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


def test_terminal_four_stop_tour_over_ros(map_path, capsys):
    """Follow all four legs while the robot remains at the first saved pose."""
    store = WaypointStore(map_path)
    for index, name in enumerate(TOUR_POIS):
        store.save(name, {'x': float(index), 'y': 0.0, 'yaw': 0.0})
    rclpy.init()
    node = TourCoordinator()
    node.map_path = str(map_path)
    node.current_position = lambda: (0.0, 0.0)
    probe = Node('tour_terminal_integration_test')

    def execute(goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(probe, NavigateToPose, 'navigate_to_pose', execute)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    try:
        for index, expected in enumerate(TOUR_POIS):
            terminal = TourTerminal('give tour' if index == 0 else 'continue tour')
            executor.add_node(terminal)
            deadline = time.monotonic() + 10.0
            while (not node.navigator.server_is_ready() or node.external_navigation_active
                   or terminal.publisher.get_subscription_count() == 0
                   or terminal.count_publishers('/tour/status') == 0):
                assert time.monotonic() < deadline
                executor.spin_once(timeout_sec=0.1)
            terminal.send()
            while not terminal.finished:
                assert time.monotonic() < deadline
                executor.spin_once(timeout_sec=0.1)
            assert terminal.exit_code == 0
            assert node.destination == expected
            assert expected not in node.remaining
            assert node.visited == list(TOUR_POIS[:index + 1])
            executor.remove_node(terminal)
            terminal.destroy_node()
        assert node.state == 'tour_complete'
        output = capsys.readouterr().out
        for name in TOUR_POIS:
            assert f'Closest POI is: {name}, navigating to {name}' in output
            assert f'Arrived at {name}' in output
        assert 'Tour complete.' in output
    finally:
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


def test_terminal_executable_over_ros(map_path):
    """Exercise the installed terminal command against a ROS action server."""
    store = WaypointStore(map_path)
    for index, name in enumerate(TOUR_POIS):
        store.save(name, {'x': float(index), 'y': 0.0, 'yaw': 0.0})
    rclpy.init()
    node = TourCoordinator()
    node.map_path = str(map_path)
    node.current_position = lambda: (0.0, 0.0)
    probe = Node('tour_terminal_executable_test')

    def execute(goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()

    server = ActionServer(probe, NavigateToPose, 'navigate_to_pose', execute)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    process = None
    try:
        deadline = time.monotonic() + 15.0
        while not node.navigator.server_is_ready():
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=0.1)
        process = subprocess.Popen(
            ['ros2', 'run', 'reactive_navigation', 'tour_terminal', 'give tour'],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        while process.poll() is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert process.poll() is not None, 'Tour terminal did not finish.'
        output, error = process.communicate()
        assert process.returncode == 0, error
        assert 'Closest POI is: Bathroom, navigating to Bathroom' in output
        assert 'Arrived at Bathroom' in output
        assert 'Bathroom' not in node.remaining
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.communicate()
        server.destroy()
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()
