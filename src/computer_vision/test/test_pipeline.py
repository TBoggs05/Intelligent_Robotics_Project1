import importlib
import json
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

pytest.importorskip('ultralytics')
ContextManager = importlib.import_module('computer_vision.context_manager').ContextManager
ObjectDetection = importlib.import_module('computer_vision.object_detection').ObjectDetection


@pytest.mark.parametrize('shutdown_exception', [KeyboardInterrupt, ExternalShutdownException])
def test_context_manager_shutdown_is_idempotent(monkeypatch, shutdown_exception):
    module = importlib.import_module('computer_vision.context_manager')
    node = Mock()
    monkeypatch.setattr(module, 'ContextManager', Mock(return_value=node))
    monkeypatch.setattr(module.rclpy, 'init', Mock())
    monkeypatch.setattr(module.rclpy, 'spin', Mock(side_effect=shutdown_exception))
    shutdown = Mock()
    monkeypatch.setattr(module.rclpy, 'try_shutdown', shutdown)
    module.main()
    node.destroy_node.assert_called_once()
    shutdown.assert_called_once()


def test_camera_to_context_with_map_pose(monkeypatch):
    class Box:
        cls = [0]
        conf = [0.9]
        xywh = [np.array([125.0, 100.0, 40.0, 20.0])]

    class Result:
        boxes = [Box()]
        names = {0: 'chair'}

        def plot(self):
            return np.zeros((250, 250, 3), dtype=np.uint8)

    monkeypatch.setattr(
        'computer_vision.object_detection.YOLO',
        lambda path: lambda image, **kwargs: [Result()],
    )
    rclpy.init()
    executor = SingleThreadedExecutor()
    detector = ObjectDetection()
    context = ContextManager()
    probe = Node('cv_pipeline_test')
    received = []
    publisher = probe.create_publisher(
        Image, '/oakd/rgb/preview/image_raw', qos_profile_sensor_data)
    probe.create_subscription(
        String, '/interpreted_context', lambda msg: received.append(json.loads(msg.data)), 10)
    for node in (detector, context, probe):
        executor.add_node(node)
    try:
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_link'
        transform.header.stamp = context.get_clock().now().to_msg()
        transform.transform.translation.x = 1.5
        transform.transform.rotation.w = 1.0
        context.tf_buffer.set_transform(transform, 'test')
        context.update_robot_pose()
        image = CvBridge().cv2_to_imgmsg(np.zeros((250, 250, 3), dtype=np.uint8), 'bgr8')
        deadline = time.monotonic() + 10.0
        while not received and time.monotonic() < deadline:
            publisher.publish(image)
            executor.spin_once(timeout_sec=0.1)
        assert received
        assert received[-1]['robot_pose']['frame'] == 'map'
        assert received[-1]['robot_pose']['x'] == 1.5
        assert received[-1]['objects'][0]['name'] == 'chair'
        assert received[-1]['objects'][0]['position'] == 'center'
    finally:
        executor.shutdown()
        for node in (detector, context, probe):
            node.destroy_node()
        rclpy.shutdown()
