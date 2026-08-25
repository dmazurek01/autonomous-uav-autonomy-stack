#!/usr/bin/env python3
"""Publishes a fixed mission waypoint list once, plus matching RViz markers
so the intended path is visible before/alongside the actual flown path.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray


def ned_to_enu(x, y, z):
    return (y, x, -z)


class WaypointPublisher(Node):
    def __init__(self):
        super().__init__('waypoint_publisher_node')

        # TRANSIENT_LOCAL so a late-joining subscriber (e.g. the control
        # node starting a moment after this one) still receives the last
        # published message - the opposite tradeoff from the continuously-
        # streaming PX4 topics, which use BEST_EFFORT/VOLATILE instead.
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.publisher = self.create_publisher(
            Float64MultiArray, '/mission/waypoints', qos_profile)
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/viz/waypoint_markers', qos_profile)

        # Each waypoint is (x, y, z, segment_duration_seconds) in NED
        # meters - segment_duration is how long the quintic trajectory
        # should take to travel from the PREVIOUS point to this one.
        self.waypoints = [
            (0.0, 0.0, -5.0, 5.0),
            (5.0, 0.0, -5.0, 6.0),
            (5.0, 5.0, -5.0, 6.0),
            (0.0, 0.0, -5.0, 8.0),
        ]

        self.timer = self.create_timer(2.0, self.publish_all)
        self.published = False

    def publish_all(self):
        if self.published:
            return

        msg = Float64MultiArray()
        flat = []
        for wp in self.waypoints:
            flat.extend(wp)
        msg.data = flat
        self.publisher.publish(msg)

        markers = MarkerArray()
        for i, (x, y, z, _duration) in enumerate(self.waypoints):
            ex, ey, ez = ned_to_enu(x, y, z)

            sphere = Marker()
            sphere.header.frame_id = 'map'
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = 'waypoints'
            sphere.id = i
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = ex
            sphere.pose.position.y = ey
            sphere.pose.position.z = ez
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.5
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 0.6, 0.0, 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header.frame_id = 'map'
            label.header.stamp = sphere.header.stamp
            label.ns = 'waypoint_labels'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = ex
            label.pose.position.y = ey
            label.pose.position.z = ez + 0.8
            label.pose.orientation.w = 1.0
            label.scale.z = 0.4
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'WP{i}'
            markers.markers.append(label)

        self.marker_publisher.publish(markers)
        self.get_logger().info(f'Published {len(self.waypoints)} waypoints + markers')
        self.published = True


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
