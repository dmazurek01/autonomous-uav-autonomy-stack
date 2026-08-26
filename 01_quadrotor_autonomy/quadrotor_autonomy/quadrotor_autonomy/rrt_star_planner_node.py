#!/usr/bin/env python3
"""3D RRT* motion planning with sphere/box obstacles and required
pass-through "gates".

RRT* extends plain RRT with two key steps that make it converge toward
the truly shortest path (not just *a* path) as iterations increase:
  - choose the BEST PARENT for a new node (checking all nearby nodes for
    the lowest total path cost, not just connecting to the nearest one)
  - REWIRE nearby existing nodes through the new node if that's cheaper

Gates (required pass-through points) are handled by running RRT*
independently, once PER LEG (start->gate1, gate1->gate2, ..., ->goal),
using each gate as both a real goal and the next leg's real start. This
structurally GUARANTEES passing through every gate, rather than merely
encouraging it via a reward.
"""

import math
import random

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray


def ned_to_enu(x, y, z):
    return (y, x, -z)


class Obstacle:
    def point_in_collision(self, p):
        raise NotImplementedError

    def marker(self, marker_id):
        raise NotImplementedError


class SphereObstacle(Obstacle):
    def __init__(self, x, y, z, radius):
        self.center = np.array([x, y, z])
        self.radius = radius

    def point_in_collision(self, p):
        return np.linalg.norm(np.array(p) - self.center) <= self.radius

    def marker(self, marker_id):
        ex, ey, ez = ned_to_enu(*self.center)
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'obstacles'
        m.id = marker_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = ex
        m.pose.position.y = ey
        m.pose.position.z = ez
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = self.radius * 2
        m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.1, 0.1, 0.5
        return m


class BoxObstacle(Obstacle):
    def __init__(self, x_min, y_min, z_min, x_max, y_max, z_max):
        self.min_corner = np.array([x_min, y_min, z_min])
        self.max_corner = np.array([x_max, y_max, z_max])

    def point_in_collision(self, p):
        p = np.array(p)
        return bool(np.all(p >= self.min_corner) and np.all(p <= self.max_corner))

    def marker(self, marker_id):
        center = (self.min_corner + self.max_corner) / 2.0
        size = self.max_corner - self.min_corner
        ex, ey, ez = ned_to_enu(*center)
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'obstacles'
        m.id = marker_id
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = ex
        m.pose.position.y = ey
        m.pose.position.z = ez
        m.pose.orientation.w = 1.0
        # NED->ENU swaps x/y, so box extents swap accordingly; z size unaffected by sign flip
        m.scale.x = abs(size[1])
        m.scale.y = abs(size[0])
        m.scale.z = abs(size[2])
        m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.4, 0.1, 0.5
        return m


class Gate:
    """A required pass-through point, drawn as a ring in RViz.
    axis is the direction the hoop faces ('x', 'y', or 'z')."""

    def __init__(self, x, y, z, radius=1.0, axis='x'):
        self.center = np.array([x, y, z])
        self.radius = radius
        self.axis = axis

    def ring_marker(self, marker_id, num_points=24):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'gates'
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.08
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 0.9, 1.0

        for i in range(num_points + 1):
            angle = 2 * math.pi * i / num_points
            if self.axis == 'x':
                offset = np.array([0.0, math.cos(angle), math.sin(angle)]) * self.radius
            elif self.axis == 'y':
                offset = np.array([math.cos(angle), 0.0, math.sin(angle)]) * self.radius
            else:
                offset = np.array([math.cos(angle), math.sin(angle), 0.0]) * self.radius

            point = self.center + offset
            ex, ey, ez = ned_to_enu(*point)
            m.points.append(Point(x=ex, y=ey, z=ez))

        return m


def segment_collision_free(p1, p2, obstacles, resolution=0.3):
    """Samples points along the segment p1->p2 and checks each against
    every obstacle. Simple and robust, if not the most efficient."""
    p1 = np.array(p1)
    p2 = np.array(p2)
    dist = np.linalg.norm(p2 - p1)
    steps = max(2, int(dist / resolution))
    for i in range(steps + 1):
        t = i / steps
        point = p1 + t * (p2 - p1)
        for obs in obstacles:
            if obs.point_in_collision(point):
                return False
    return True


class RRTNode:
    def __init__(self, point, parent=None, cost=0.0):
        self.point = np.array(point, dtype=float)
        self.parent = parent
        self.cost = cost


class RRTStarPlanner:
    def __init__(self, start, goal, obstacles, bounds, step_size=1.5,
                 goal_sample_rate=0.1, search_radius=3.0, max_iterations=2000,
                 goal_tolerance=0.5):
        self.start = RRTNode(start)
        self.goal_point = np.array(goal, dtype=float)
        self.obstacles = obstacles
        self.bounds = bounds  # ((x_min, x_max), (y_min, y_max), (z_min, z_max))
        self.step_size = step_size
        self.goal_sample_rate = goal_sample_rate
        self.search_radius = search_radius
        self.max_iterations = max_iterations
        self.goal_tolerance = goal_tolerance

        self.nodes = [self.start]
        self.goal_node = None

    def random_sample(self):
        if random.random() < self.goal_sample_rate:
            return self.goal_point.copy()
        x = random.uniform(*self.bounds[0])
        y = random.uniform(*self.bounds[1])
        z = random.uniform(*self.bounds[2])
        return np.array([x, y, z])

    def nearest_node(self, point):
        dists = [np.linalg.norm(n.point - point) for n in self.nodes]
        return self.nodes[int(np.argmin(dists))]

    def steer(self, from_point, to_point):
        direction = to_point - from_point
        dist = np.linalg.norm(direction)
        if dist <= self.step_size:
            return to_point
        return from_point + (direction / dist) * self.step_size

    def near_nodes(self, point):
        return [n for n in self.nodes
                if np.linalg.norm(n.point - point) <= self.search_radius]

    def plan(self):
        for _ in range(self.max_iterations):
            sample = self.random_sample()
            nearest = self.nearest_node(sample)
            new_point = self.steer(nearest.point, sample)

            if not segment_collision_free(nearest.point, new_point, self.obstacles):
                continue

            # Choose the BEST PARENT among nearby nodes, not just nearest
            neighbors = self.near_nodes(new_point)
            best_parent = nearest
            best_cost = nearest.cost + np.linalg.norm(new_point - nearest.point)

            for n in neighbors:
                if not segment_collision_free(n.point, new_point, self.obstacles):
                    continue
                candidate_cost = n.cost + np.linalg.norm(new_point - n.point)
                if candidate_cost < best_cost:
                    best_parent = n
                    best_cost = candidate_cost

            new_node = RRTNode(new_point, parent=best_parent, cost=best_cost)
            self.nodes.append(new_node)

            # REWIRE: check if routing nearby nodes through the new node
            # is now cheaper than their current path
            for n in neighbors:
                if n is best_parent:
                    continue
                if not segment_collision_free(new_point, n.point, self.obstacles):
                    continue
                candidate_cost = new_node.cost + np.linalg.norm(n.point - new_point)
                if candidate_cost < n.cost:
                    n.parent = new_node
                    n.cost = candidate_cost

            if np.linalg.norm(new_point - self.goal_point) <= self.goal_tolerance:
                if self.goal_node is None or new_node.cost < self.goal_node.cost:
                    self.goal_node = new_node

        return self.extract_path()

    def extract_path(self):
        if self.goal_node is None:
            return None
        path = []
        node = self.goal_node
        while node is not None:
            path.append(node.point.tolist())
            node = node.parent
        path.reverse()
        path.append(self.goal_point.tolist())
        return path


def shortcut_path(path, obstacles, max_passes=100):
    """Post-process: skip intermediate waypoints wherever a direct
    collision-free line exists, reducing RRT*'s inherent jaggedness."""
    if path is None or len(path) <= 2:
        return path

    path = [np.array(p) for p in path]
    for _ in range(max_passes):
        improved = False
        i = 0
        while i < len(path) - 2:
            j = len(path) - 1
            while j > i + 1:
                if segment_collision_free(path[i], path[j], obstacles):
                    del path[i + 1:j]
                    improved = True
                    break
                j -= 1
            i += 1
        if not improved:
            break
    return [p.tolist() for p in path]


def plan_leg(start, goal, obstacles, bounds, logger, leg_name):
    logger.info(f'Planning leg: {leg_name}')
    planner = RRTStarPlanner(
        start=start, goal=goal, obstacles=obstacles, bounds=bounds,
        step_size=1.0, goal_sample_rate=0.15, search_radius=2.5,
        max_iterations=3000, goal_tolerance=0.4,
    )
    raw_path = planner.plan()
    if raw_path is None:
        logger.error(f'Leg {leg_name} FAILED - no path found')
        return None
    logger.info(f'Leg {leg_name}: {len(raw_path)} raw points, cost={planner.goal_node.cost:.2f}m')
    final = shortcut_path(raw_path, obstacles)
    logger.info(f'Leg {leg_name}: shortcut to {len(final)} points')
    return final


class RRTStarNode(Node):
    def __init__(self):
        super().__init__('rrt_star_planner_node')

        waypoint_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.waypoint_publisher = self.create_publisher(
            Float64MultiArray, '/mission/waypoints', waypoint_qos)
        self.obstacle_marker_publisher = self.create_publisher(
            MarkerArray, '/viz/obstacle_markers', waypoint_qos)
        self.gate_marker_publisher = self.create_publisher(
            MarkerArray, '/viz/gate_markers', waypoint_qos)
        self.final_path_publisher = self.create_publisher(
            Path, '/viz/rrt_final_path', waypoint_qos)

        # --- Mission definition (NED meters). Gates and the box obstacle
        # are placed to force real S-shaped direction changes - an
        # earlier version had everything along one diagonal, which
        # produced a nearly-straight "optimal" path that didn't really
        # exercise the algorithm. ---
        start = (0.0, 0.0, -5.0)
        goal = (2.0, 16.0, -5.0)

        self.obstacles = [
            SphereObstacle(6.0, 4.0, -5.0, radius=2.0),
            BoxObstacle(1.0, 9.0, -8.0, 9.0, 11.0, -2.0),
            SphereObstacle(3.0, 13.0, -5.0, radius=1.8),
        ]

        self.gates = [
            Gate(10.0, 3.0, -5.0, radius=1.2, axis='y'),
            Gate(0.0, 12.0, -5.0, radius=1.2, axis='x'),
        ]

        bounds = ((-3.0, 14.0), (-3.0, 18.0), (-8.0, -2.0))

        checkpoints = [start] + [tuple(g.center) for g in self.gates] + [goal]
        self.get_logger().info(
            f'Planning {len(checkpoints) - 1} legs through {len(self.gates)} gate(s)...'
        )

        full_path = []
        success = True
        for i in range(len(checkpoints) - 1):
            leg_result = plan_leg(
                checkpoints[i], checkpoints[i + 1], self.obstacles, bounds,
                self.get_logger(), f'{i + 1}/{len(checkpoints) - 1}'
            )
            if leg_result is None:
                success = False
                break
            if full_path and full_path[-1] == leg_result[0]:
                full_path.extend(leg_result[1:])
            else:
                full_path.extend(leg_result)

        if not success:
            self.get_logger().error('Mission planning FAILED on one or more legs.')
            self.final_path = None
        else:
            self.final_path = full_path
            self.get_logger().info(f'Full mission path: {len(full_path)} total points')

        self.timer = self.create_timer(2.0, self.publish_everything)
        self.published = False

    def publish_everything(self):
        if self.published:
            return
        self.publish_obstacle_markers()
        self.publish_gate_markers()
        if self.final_path is not None:
            self.publish_path_viz(self.final_path, self.final_path_publisher)
            self.publish_waypoints(self.final_path)
        self.published = True

    def publish_obstacle_markers(self):
        markers = MarkerArray()
        for i, obs in enumerate(self.obstacles):
            markers.markers.append(obs.marker(i))
        self.obstacle_marker_publisher.publish(markers)

    def publish_gate_markers(self):
        markers = MarkerArray()
        for i, gate in enumerate(self.gates):
            markers.markers.append(gate.ring_marker(i))
        self.gate_marker_publisher.publish(markers)

    def publish_path_viz(self, path_points, publisher):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for p in path_points:
            ex, ey, ez = ned_to_enu(*p)
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = path_msg.header.stamp
            pose.pose.position.x = ex
            pose.pose.position.y = ey
            pose.pose.position.z = ez
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        publisher.publish(path_msg)

    def publish_waypoints(self, path_points):
        cruise_speed = 1.5
        flat = []
        prev = np.array(path_points[0])
        for p in path_points[1:]:
            p_arr = np.array(p)
            dist = np.linalg.norm(p_arr - prev)
            duration = max(2.0, dist / cruise_speed)
            flat.extend([p[0], p[1], p[2], duration])
            prev = p_arr

        msg = Float64MultiArray()
        msg.data = flat
        self.waypoint_publisher.publish(msg)
        self.get_logger().info(f'Published {len(flat) // 4} waypoints to /mission/waypoints')


def main(args=None):
    rclpy.init(args=args)
    node = RRTStarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
