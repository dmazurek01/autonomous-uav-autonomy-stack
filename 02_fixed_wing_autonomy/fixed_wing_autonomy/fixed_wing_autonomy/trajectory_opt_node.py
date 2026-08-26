#!/usr/bin/env python3
"""ROS 2 node: solves a full multi-gate, multi-segment time-optimal
trajectory at startup, then publishes it for RViz - including a
speed-colored path (blue=slow, red=fast), which is the visual signature
of genuine time-optimality: the aircraft visibly accelerates on straights
and slows only where the geometry actually demands it.

If a segment fails even after solve_segment_robust's automatic
splitting, this logs exactly which leg failed and still publishes
whatever DID solve, rather than crashing with nothing to show.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from fixed_wing_autonomy.aircraft_dynamics import AircraftParameters
from fixed_wing_autonomy.trajectory_optimizer import solve_multi_segment


def ned_to_enu(x, y, z):
    return (y, x, -z)


def speed_to_color(v, vmin, vmax):
    """Blue (slow) -> green -> red (fast)."""
    if vmax - vmin < 1e-6:
        frac = 0.5
    else:
        frac = max(0.0, min(1.0, (v - vmin) / (vmax - vmin)))
    if frac < 0.5:
        t = frac / 0.5
        return (0.0, t, 1.0 - t)
    t = (frac - 0.5) / 0.5
    return (t, 1.0 - t, 0.0)


class TrajectoryOptNode(Node):
    def __init__(self):
        super().__init__('trajectory_opt_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.path_pub = self.create_publisher(Path, '/viz/opt_path', qos)
        self.colored_pub = self.create_publisher(MarkerArray, '/viz/opt_path_colored', qos)
        self.obstacle_pub = self.create_publisher(MarkerArray, '/viz/opt_obstacles', qos)
        self.gate_pub = self.create_publisher(MarkerArray, '/viz/opt_gates', qos)
        self.speed_label_pub = self.create_publisher(MarkerArray, '/viz/opt_speed_labels', qos)

        self.params = AircraftParameters(
            cruise_speed=16.0, min_speed=11.0, max_speed=22.0,
            max_bank_deg=40.0, max_climb_rate=3.0, max_descent_rate=4.0,
            max_accel=1.5, max_decel=2.0,
            mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
            c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
        )

        cl = self.params.required_lift_coefficient(self.params.cruise_speed, 0.0)
        self.get_logger().info(
            f'Aircraft: AR={self.params.aspect_ratio:.2f}, '
            f'Re={self.params.reynolds_number(self.params.cruise_speed):.0f}, '
            f'L/D={self.params.lift_to_drag(cl):.1f}, '
            f'stall(level)={self.params.stall_speed(0.0):.1f}m/s'
        )

        # Course (NED). Each waypoint pose = (x, y, z, heading_rad, speed).
        # Only the FINAL heading (back to base) is actually enforced by
        # solve_multi_segment - the values here for intermediate gates
        # are a rough starting assumption the solver is free to depart
        # from, which is what made this course reliably solvable (see
        # trajectory_optimizer.py's module docstring for the full story).
        cruise = self.params.cruise_speed
        self.waypoints = [
            (0.0,   0.0,   -30.0, math.radians(30),  cruise),  # start
            (70.0,  40.0,  -35.0, math.radians(30),  cruise),  # gate 1
            (100.0, 110.0, -45.0, math.radians(110), cruise),  # gate 2
            (30.0,  90.0,  -30.0, math.radians(210), cruise),  # gate 3
            (0.0,   0.0,   -30.0, math.radians(250), cruise),  # back to base
        ]
        self.waypoint_names = ['start', 'gate1', 'gate2', 'gate3', 'base']

        self.obstacles = [
            (30.0, 20.0, 6.0),
            (60.0, 70.0, 5.0),
            (90.0, 40.0, 5.5),
            (80.0, 120.0, 6.0),
            (40.0, 110.0, 5.0),
            (10.0, 60.0, 4.0),
        ]

        self.get_logger().info('Solving multi-segment time-optimal trajectory...')
        self.result = solve_multi_segment(
            self.waypoints, self.params, obstacles=self.obstacles,
            num_intervals=40, obstacle_margin=1.0, verbose=True,
        )

        if self.result['success']:
            self.get_logger().info(
                f'FULL TRAJECTORY SOLVED: total time={self.result["total_time"]:.2f}s, '
                f'{len(self.result["full_trajectory"])} points'
            )
            for i, seg in enumerate(self.result['segments']):
                self.get_logger().info(
                    f'  segment {self.waypoint_names[i]}->{self.waypoint_names[i+1]}: '
                    f'{seg["time"]:.2f}s'
                )
        else:
            fi = self.result['failed_index']
            self.get_logger().error(
                f'Segment {self.waypoint_names[fi]}->{self.waypoint_names[fi+1]} '
                f'FAILED to solve. Publishing the {fi} segment(s) that did solve.'
            )

        self.timer = self.create_timer(2.0, self.publish_all)
        self.published = False

    def publish_all(self):
        if self.published:
            return
        self.publish_obstacles()
        self.publish_gates()
        traj = self.result.get('full_trajectory', [])
        if traj:
            self.publish_path(traj)
            self.publish_colored_path(traj)
            self.publish_speed_labels(traj)
        self.published = True

    def publish_obstacles(self):
        markers = MarkerArray()
        for i, (ox, oy, r) in enumerate(self.obstacles):
            ex, ey, ez = ned_to_enu(ox, oy, -37.5)
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = 'opt_obstacles'
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = ex
            m.pose.position.y = ey
            m.pose.position.z = 25.0
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = r * 2
            m.scale.z = 50.0
            m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.1, 0.1, 0.3
            markers.markers.append(m)
        self.obstacle_pub.publish(markers)

    def publish_gates(self):
        markers = MarkerArray()
        mid = 0
        for idx in range(1, len(self.waypoints) - 1):
            wx, wy, wz, wheading, _ = self.waypoints[idx]
            ex, ey, ez = ned_to_enu(wx, wy, wz)

            sphere = Marker()
            sphere.header.frame_id = 'map'
            sphere.ns = 'opt_gates'
            sphere.id = mid
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = ex
            sphere.pose.position.y = ey
            sphere.pose.position.z = ez
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 5.0
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.1, 0.9, 0.9, 0.4
            markers.markers.append(sphere)

            arrow = Marker()
            arrow.header.frame_id = 'map'
            arrow.ns = 'opt_gate_headings'
            arrow.id = mid
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = 1.0
            arrow.scale.x = 0.5
            arrow.scale.y = arrow.scale.z = 1.0
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.1, 0.9, 0.9, 1.0
            dx, dy, _ = ned_to_enu(math.cos(wheading) * 6.0, math.sin(wheading) * 6.0, 0.0)
            arrow.points = [Point(x=ex, y=ey, z=ez), Point(x=ex + dx, y=ey + dy, z=ez)]
            markers.markers.append(arrow)
            mid += 1

        self.gate_pub.publish(markers)

    def publish_path(self, traj):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for s in traj:
            ex, ey, ez = ned_to_enu(s[0], s[1], s[2])
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = path_msg.header.stamp
            pose.pose.position.x = ex
            pose.pose.position.y = ey
            pose.pose.position.z = ez
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        self.path_pub.publish(path_msg)

    def publish_colored_path(self, traj):
        speeds = [s[4] for s in traj]
        vmin, vmax = min(speeds), max(speeds)

        markers = MarkerArray()
        line = Marker()
        line.header.frame_id = 'map'
        line.ns = 'opt_colored'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.7
        line.color.a = 1.0

        for s in traj:
            ex, ey, ez = ned_to_enu(s[0], s[1], s[2])
            line.points.append(Point(x=ex, y=ey, z=ez))
            r, g, b = speed_to_color(s[4], vmin, vmax)
            line.colors.append(ColorRGBA(r=r, g=g, b=b, a=1.0))

        markers.markers.append(line)
        self.colored_pub.publish(markers)

    def publish_speed_labels(self, traj):
        markers = MarkerArray()
        mid = 0
        for i in range(0, len(traj), 10):  # every ~10th point, avoid clutter
            s = traj[i]
            ex, ey, ez = ned_to_enu(s[0], s[1], s[2])
            label = Marker()
            label.header.frame_id = 'map'
            label.ns = 'opt_speed'
            label.id = mid
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = ex
            label.pose.position.y = ey
            label.pose.position.z = ez + 2.0
            label.pose.orientation.w = 1.0
            label.scale.z = 1.5
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'{s[4]:.1f}'
            markers.markers.append(label)
            mid += 1
        self.speed_label_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryOptNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
