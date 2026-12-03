import math
import time

import pytest
import rclpy
from geometry_msgs.msg import Quaternion
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from wiz_interfaces.msg import Telemetry
from wiz_status.telemetry_tf import TelemetryTf


def _lookup(nodes, buffer, timeout_sec=5.0):
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=0.05)
        if buffer.can_transform('map', 'base_link', Time()):
            return buffer.lookup_transform('map', 'base_link', Time())
    return None


def _telemetry(x, y, z, yaw):
    msg = Telemetry()
    msg.position.x, msg.position.y, msg.position.z = x, y, z
    msg.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return msg


def test_telemetry_becomes_map_to_base_link_transform():
    rclpy.init()
    tf_node = TelemetryTf()
    talker = Node('test_tf_talker')
    pub = talker.create_publisher(Telemetry, '/wiz/telemetry', 10)
    buffer = Buffer(cache_time=Duration(seconds=10))
    listener = TransformListener(buffer, talker, spin_thread=False)
    try:
        msg = _telemetry(2.0, -1.5, 3.0, math.pi / 2)
        deadline = time.monotonic() + 5.0
        found = None
        while found is None and time.monotonic() < deadline:
            pub.publish(msg)
            found = _lookup([tf_node, talker], buffer, timeout_sec=0.5)
        assert found is not None, 'no map -> base_link transform received'
        tr = found.transform
        assert (tr.translation.x, tr.translation.y, tr.translation.z) == pytest.approx((2.0, -1.5, 3.0))
        assert tr.rotation.z == pytest.approx(math.sin(math.pi / 4))
        assert tr.rotation.w == pytest.approx(math.cos(math.pi / 4))
        assert found.header.frame_id == 'map' and found.child_frame_id == 'base_link'
    finally:
        del listener
        tf_node.destroy_node()
        talker.destroy_node()
        rclpy.shutdown()


def test_invalid_orientation_is_not_published():
    rclpy.init()
    tf_node = TelemetryTf()
    talker = Node('test_tf_bad_talker')
    pub = talker.create_publisher(Telemetry, '/wiz/telemetry', 10)
    buffer = Buffer()
    listener = TransformListener(buffer, talker, spin_thread=False)
    try:
        bad = _telemetry(1.0, 1.0, 1.0, 0.0)
        bad.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=0.0)   # all-zero quaternion
        for _ in range(10):
            pub.publish(bad)
        assert _lookup([tf_node, talker], buffer, timeout_sec=1.5) is None
    finally:
        del listener
        tf_node.destroy_node()
        talker.destroy_node()
        rclpy.shutdown()
