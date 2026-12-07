"""Send a tour command and report its progress in the terminal."""

import argparse
import json
import sys
import time
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class TourTerminal(Node):
    """Follow status updates for one interactive tour command."""

    def __init__(self, command):
        """Create the command publisher and status subscriber."""
        super().__init__('tour_terminal')
        self.command_text = command
        self.request_id = str(uuid.uuid4())
        self.started = False
        self.finished = False
        self.exit_code = 1
        self.publisher = self.create_publisher(String, '/tour/command', 10)
        self.subscription = self.create_subscription(String, '/tour/status', self.status, 10)

    def send(self):
        """Send one uniquely identified command."""
        message = String()
        message.data = json.dumps({'command': self.command_text, 'request_id': self.request_id})
        self.publisher.publish(message)

    def status(self, message):
        """Display only state changes belonging to this command."""
        try:
            status = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(status, dict) or status.get('request_id') != self.request_id:
            return
        if self.finished:
            return
        if status.get('error'):
            print(f'Error: {status["error"]}', file=sys.stderr, flush=True)
            self.finished = True
            return
        state = status.get('state')
        destination = status.get('destination')
        if state in ('navigating', 'arrived', 'tour_complete') and destination:
            if not self.started:
                print(f'Closest POI is: {destination}, navigating to {destination}', flush=True)
                self.started = True
        if state in ('arrived', 'tour_complete') and destination:
            print(f'Arrived at {destination}', flush=True)
            remaining = status.get('remaining', [])
            if remaining:
                print(f'Remaining stops: {", ".join(remaining)}', flush=True)
            if state == 'tour_complete':
                print('Tour complete.', flush=True)
            self.exit_code = 0
            self.finished = True


def main(args=None):
    """Publish the command and wait for its result without canceling on Ctrl-C."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['give tour', 'continue tour'])
    options = parser.parse_args(args)
    rclpy.init()
    node = TourTerminal(options.command)
    try:
        deadline = time.monotonic() + 10.0
        while (node.publisher.get_subscription_count() == 0
               or node.count_publishers('/tour/status') == 0):
            if time.monotonic() >= deadline:
                print('Error: Tour coordinator unavailable; check pjmap and robot setup.',
                      file=sys.stderr, flush=True)
                return 1
            rclpy.spin_once(node, timeout_sec=0.1)
        node.send()
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node.started and time.monotonic() >= deadline:
                print('Error: No response from the tour coordinator. Check pjstatus before '
                      'retrying; the command may have been received.', file=sys.stderr, flush=True)
                return 1
        return node.exit_code
    except KeyboardInterrupt:
        print('\nStopped waiting; navigation was not canceled. Use pjcancel to cancel.',
              file=sys.stderr, flush=True)
        return 130
    except ExternalShutdownException:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
