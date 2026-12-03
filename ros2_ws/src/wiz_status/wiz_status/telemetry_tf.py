"""Publish the drone pose from /wiz/telemetry as the TF transform map -> base_link.

Each Telemetry message's position and orientation are taken as the pose of
the drone body (``base_link``) in the ``map`` frame, the same reading
terrain_node uses to place frames in its map. Broadcasting it as TF lets
rviz2 (and any other node) place ``base_link`` data, such as the
single-frame terrain grid, in the map.

The transform is stamped with the telemetry stamp (or now, if unset). It is
only as good as the telemetry: with the simulated status_publisher it is a
simulated pose.
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from wiz_interfaces.msg import Telemetry

PARENT_FRAME = 'map'
CHILD_FRAME = 'base_link'


def transform_from_telemetry(msg: Telemetry, stamp) -> TransformStamped:
    """The map -> base_link transform for one Telemetry message."""
    t = TransformStamped()
    t.header.stamp = stamp
    t.header.frame_id = PARENT_FRAME
    t.child_frame_id = CHILD_FRAME
    t.transform.translation.x = msg.position.x
    t.transform.translation.y = msg.position.y
    t.transform.translation.z = msg.position.z
    t.transform.rotation = msg.orientation
    return t


class TelemetryTf(Node):

    def __init__(self, **kwargs):
        super().__init__('telemetry_tf', **kwargs)
        self._broadcaster = TransformBroadcaster(self)
        self.create_subscription(Telemetry, '/wiz/telemetry', self._on_telemetry, 10)
        self.get_logger().info(
            f'telemetry_tf started: /wiz/telemetry -> TF {PARENT_FRAME} -> {CHILD_FRAME}'
        )

    def _on_telemetry(self, msg: Telemetry) -> None:
        q = msg.orientation
        norm = (q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2) ** 0.5
        if not 0.9 < norm < 1.1:
            self.get_logger().warn(
                f'telemetry orientation is not a unit quaternion (norm {norm:.3f}); '
                'transform not published',
                throttle_duration_sec=5.0,
            )
            return
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
        self._broadcaster.sendTransform(transform_from_telemetry(msg, stamp))


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
