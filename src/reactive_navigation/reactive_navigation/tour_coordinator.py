"""Coordinate interactive named-location tours through ROS topics."""

import json
import math

from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from reactive_navigation.robot_state import State
from reactive_navigation.tour_guide_node import waypoint_goal, WaypointStore
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


TOUR_POIS = (
    'Bathroom',
    'ConocoPhilips_Student_Lounge',
    'Dr_Hougens_office',
    'Youngblood_Energy_Library',
)


def normalized_name(name):
    """Normalize common case and punctuation differences in location names."""
    return ''.join(character for character in name.casefold() if character.isalnum())


def resolve_name(name, locations):
    """Resolve an exact or unambiguous normalized saved name."""
    if name in locations:
        return name
    key = normalized_name(name)
    if key == 'conocophillipsstudentlounge':
        key = 'conocophilipsstudentlounge'
    matches = [saved for saved in locations if normalized_name(saved) == key]
    if not matches and key == 'conocophilipsstudentlounge':
        matches = [saved for saved in locations
                   if normalized_name(saved) == 'conocophillipsstudentlounge']
    if len(matches) != 1:
        raise ValueError(f'Unknown or ambiguous location {name!r}; use pjwaypoint list.')
    return matches[0]


class TourCoordinator(Node):
    """Accept commands and publish a snapshot of tour and navigation state."""

    def __init__(self):
        """Connect to localization, Nav2, and the command/status topics."""
        super().__init__('tour_coordinator')
        self.declare_parameter('map', '')
        self.declare_parameter('base_frame', 'base_link')
        self.map_path = self.get_parameter('map').value
        self.base_frame = self.get_parameter('base_frame').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigator = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.state = 'idle'
        self.destination = None
        self.remaining = []
        self.visited = []
        self.tour_active = False
        self.tour_leg = False
        self.error = None
        self.goal_handle = None
        self.cancel_requested = False
        self.pending_detour = None
        self._starting_detour = False
        self.request_id = None
        self.active_request_id = None
        self.external_navigation_active = False
        self.control_state = 'unknown'
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/tour/status', qos)
        self.command_sub = self.create_subscription(String, '/tour/command', self.command, 10)
        self.nav_status_sub = self.create_subscription(
            GoalStatusArray, '/navigate_to_pose/_action/status', self.nav_status, qos)
        self.brain_sub = self.create_subscription(Int32, '/robot_state', self.brain_status, 10)
        self.status_timer = self.create_timer(1.0, self.publish_status)
        self.publish_status()

    def nav_status(self, message):
        """Observe active Nav2 goals, including those from other clients."""
        active = any(
            item.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                            GoalStatus.STATUS_CANCELING)
            for item in message.status_list
        )
        if active != self.external_navigation_active:
            self.external_navigation_active = active
            self.publish_status()

    def brain_status(self, message):
        """Expose the brain's actual arbitration mode to status consumers."""
        try:
            state = State(message.data).name.lower()
        except ValueError:
            state = 'unknown'
        if state != self.control_state:
            self.control_state = state
            self.publish_status()

    def publish_status(self):
        """Publish the latest state for late and ordinary subscribers."""
        message = String()
        message.data = json.dumps({
            'state': self.state, 'destination': self.destination,
            'tour_active': self.tour_active, 'remaining': self.remaining,
            'visited': self.visited, 'error': self.error,
            'request_id': self.request_id,
            'control_state': self.control_state,
            'nav2_active': self.external_navigation_active,
            'ready_for_qa': (self.state in ('arrived', 'tour_complete')
                             and self.control_state == 'idle'
                             and not self.external_navigation_active),
        })
        self.status_pub.publish(message)

    def current_position(self):
        """Require a fresh map-to-base transform before sending any goal."""
        try:
            transform = self.tf_buffer.lookup_transform('map', self.base_frame, Time())
        except TransformException as error:
            raise RuntimeError(f'Localization unavailable: {error}') from error
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        if abs(age) > 2.0:
            raise RuntimeError('Localization transform is stale or clocks disagree.')
        position = transform.transform.translation
        if not math.isfinite(position.x) or not math.isfinite(position.y):
            raise RuntimeError('Localization position is invalid.')
        return position.x, position.y

    def command(self, message):
        """Handle a command without blocking the ROS executor."""
        text = message.data.strip()
        request_id = None
        if text.startswith('{'):
            try:
                envelope = json.loads(text)
                if (not isinstance(envelope, dict)
                        or not isinstance(envelope.get('command'), str)
                        or not isinstance(envelope.get('request_id'), str)
                        or not envelope['request_id']):
                    raise ValueError('Command JSON requires command and request_id strings.')
                text = envelope['command'].strip()
                request_id = envelope['request_id']
            except (ValueError, json.JSONDecodeError) as error:
                self.request_id = None
                self.error = f'Invalid command JSON: {error}'
                self.publish_status()
                return
        self.request_id = request_id
        lower = text.casefold()
        if lower == 'cancel':
            self.pending_detour = None
            if self.state != 'navigating':
                self.error = 'No coordinator navigation is active.'
            else:
                self.cancel_requested = True
                if self.goal_handle is not None:
                    self.request_cancel()
                self.error = None
            self.publish_status()
            return
        if self.state == 'navigating' and lower.startswith('go '):
            try:
                if self.cancel_requested and self.pending_detour is None:
                    raise RuntimeError('Navigation is already being canceled.')
                store = WaypointStore(self.map_path)
                name = text[3:].strip()
                if name.casefold().startswith('to '):
                    name = name[3:].strip()
                name = resolve_name(name, store.locations)
                store.get(name)
                self.pending_detour = (name, request_id)
                if not self.cancel_requested:
                    self.cancel_requested = True
                    if self.goal_handle is not None:
                        self.request_cancel()
                if self.pending_detour is not None:
                    self.error = None
                self.publish_status()
            except (OSError, ValueError, RuntimeError, yaml.YAMLError) as error:
                self.error = str(error)
                self.get_logger().warning(self.error)
                self.publish_status()
            return
        if self.state == 'navigating' or (
            self.external_navigation_active and not self._starting_detour
        ):
            self.error = 'Navigation is already active; wait or cancel its owner.'
            self.publish_status()
            return
        try:
            store = WaypointStore(self.map_path)
            tour_leg = False
            new_tour = None
            if lower == 'give tour':
                new_tour = [resolve_name(name, store.locations) for name in TOUR_POIS]
                if len(set(new_tour)) != len(TOUR_POIS):
                    raise ValueError('Tour locations must resolve to four distinct saved POIs.')
                candidates = new_tour
                tour_leg = True
            elif lower == 'continue tour':
                if not self.tour_active or not self.remaining:
                    raise ValueError('No tour is active; use give tour first.')
                candidates = self.remaining
                for name in candidates:
                    store.get(name)
                tour_leg = True
            elif lower.startswith('go '):
                name = text[3:].strip()
                if name.casefold().startswith('to '):
                    name = name[3:].strip()
                candidates = [resolve_name(name, store.locations)]
            else:
                raise ValueError('Use give tour, continue tour, go <POI>, or cancel.')
            position = self.current_position()
            name = min(candidates, key=lambda item: math.hypot(
                store.locations[item]['x'] - position[0],
                store.locations[item]['y'] - position[1]))
            if not self.navigator.server_is_ready():
                raise RuntimeError('Nav2 navigate_to_pose is unavailable; check bt_navigator.')
            goal = NavigateToPose.Goal()
            goal.pose = waypoint_goal(store.get(name))
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            future = self.navigator.send_goal_async(goal)
            if new_tour is not None:
                self.remaining = list(new_tour)
                self.visited = []
                self.tour_active = True
            self.state = 'navigating'
            self.destination = name
            self.tour_leg = tour_leg
            self.active_request_id = request_id
            self.goal_handle = None
            self.cancel_requested = False
            self.error = None
            self.publish_status()
            future.add_done_callback(self.goal_response)
        except (OSError, ValueError, RuntimeError, yaml.YAMLError) as error:
            self.error = str(error)
            self.get_logger().warning(self.error)
            self.publish_status()

    def goal_response(self, future):
        """Track acceptance and subscribe to the actual Nav2 result."""
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('Nav2 rejected the navigation goal.')
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(self.goal_result)
            if self.cancel_requested:
                self.request_cancel()
        except Exception as error:
            self.finish_failure(f'Navigation goal failed: {error}')

    def request_cancel(self):
        """Cancel only the goal issued by this coordinator."""
        try:
            self.goal_handle.cancel_goal_async().add_done_callback(self.cancel_response)
        except Exception as error:
            self.pending_detour = None
            self.cancel_requested = False
            self.error = f'Cancellation failed: {error}'
            self.publish_status()

    def cancel_response(self, future):
        """Report an unconfirmed cancellation without claiming the robot stopped."""
        try:
            if not future.result().goals_canceling:
                raise RuntimeError('Nav2 did not confirm cancellation.')
        except Exception as error:
            self.pending_detour = None
            self.cancel_requested = False
            self.error = f'Cancellation failed: {error}'
            self.publish_status()

    def start_detour(self, detour):
        name, request_id = detour
        command = f'go {name}'
        if request_id is not None:
            command = json.dumps({'command': command, 'request_id': request_id})
        self._starting_detour = True
        try:
            self.command(String(data=command))
        finally:
            self._starting_detour = False

    def goal_result(self, future):
        """Mark a stop visited only after Nav2 reports success."""
        self.request_id = self.active_request_id
        try:
            status = future.result().status
            if status == GoalStatus.STATUS_CANCELED and self.pending_detour is not None:
                detour = self.pending_detour
                self.pending_detour = None
                self.finish_failure(f'Navigation did not succeed (status {status}).')
                self.start_detour(detour)
                return
            if status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'Navigation did not succeed (status {status}).')
            detour = self.pending_detour
            self.pending_detour = None
            if self.tour_leg:
                self.remaining.remove(self.destination)
                self.visited.append(self.destination)
            if self.tour_leg and not self.remaining:
                self.tour_active = False
                self.state = 'tour_complete'
                self.get_logger().info('Tour complete.')
            else:
                self.state = 'arrived'
                self.get_logger().info(f'Arrived at {self.destination}.')
            self.goal_handle = None
            self.error = None
            self.publish_status()
            if detour is not None:
                self.start_detour(detour)
        except Exception as error:
            self.finish_failure(str(error))

    def finish_failure(self, error):
        """Return to waiting after a rejected, canceled, or failed goal."""
        self.pending_detour = None
        self.request_id = self.active_request_id
        self.state = 'idle'
        self.goal_handle = None
        self.error = error
        self.get_logger().warning(error)
        self.publish_status()


def main(args=None):
    """Run the persistent tour coordinator."""
    rclpy.init(args=args)
    node = TourCoordinator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
