#!/usr/bin/env python3
"""Dubins-RRT*: RRT* where every nearest-neighbor, steering, and rewiring
decision uses the REAL, exact Dubins path length and geometry - not a
Euclidean approximation. The tree genuinely respects the aircraft's
minimum turning radius at every single step, not just in the final path.

A real, documented practical issue and its fix: requiring a tree node to
land within a tight combined position+heading tolerance of the goal
DURING the search is a much harder target than matching position alone -
a node near the goal but facing the wrong way requires an actual loop-
around maneuver to fix, which can push the "distance" well past even a
loose tolerance. The search can build a large, genuinely good tree and
still report failure purely because of how strict that in-loop check is.
The fix implemented here: after the main search, do one best-effort pass
connecting whichever tree node has the cheapest valid Dubins connection
to the goal, even if it never satisfied the strict in-loop tolerance.
"""

import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray

from fixed_wing_autonomy.dubins_path import (
    shortest_dubins_path,
    sample_dubins_path,
    pose_after_distance,
    sample_partial_path,
)


def ned_to_enu_2d(x, y):
    return (y, x)


class CircleObstacle:
    """2D circular obstacle - fixed-wing planning happens at a fixed
    cruise altitude here, so obstacles are treated as columns in the
    plane."""

    def __init__(self, x, y, radius):
        self.x = x
        self.y = y
        self.radius = radius

    def point_in_collision(self, x, y):
        return math.hypot(x - self.x, y - self.y) <= self.radius

    def marker(self, marker_id, altitude):
        ex, ey = ned_to_enu_2d(self.x, self.y)
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'dubins_obstacles'
        m.id = marker_id
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = ex
        m.pose.position.y = ey
        m.pose.position.z = -altitude
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = self.radius * 2
        m.scale.z = 6.0
        m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.1, 0.1, 0.4
        return m


def path_collision_free(start_pose, dubins_path, distance, obstacles, resolution=0.3):
    points = sample_partial_path(start_pose, dubins_path, distance, resolution)
    for (x, y, _theta) in points:
        for obs in obstacles:
            if obs.point_in_collision(x, y):
                return False
    return True


class DubinsNode:
    def __init__(self, pose, parent=None, cost=0.0):
        self.pose = pose  # (x, y, theta)
        self.parent = parent
        self.cost = cost


class DubinsRRTStar:
    def __init__(self, start, goal, obstacles, bounds, turning_radius=3.0,
                 step_size=4.0, goal_sample_rate=0.15, search_radius=8.0,
                 max_iterations=2000, goal_tolerance=1.0):
        self.start = DubinsNode(start)
        self.goal_pose = goal
        self.obstacles = obstacles
        self.bounds = bounds  # ((x_min, x_max), (y_min, y_max))
        self.turning_radius = turning_radius
        self.step_size = step_size
        self.goal_sample_rate = goal_sample_rate
        self.search_radius = search_radius
        self.max_iterations = max_iterations
        self.goal_tolerance = goal_tolerance

        self.nodes = [self.start]
        self.goal_node = None

    def random_sample(self):
        if random.random() < self.goal_sample_rate:
            return self.goal_pose
        x = random.uniform(*self.bounds[0])
        y = random.uniform(*self.bounds[1])
        theta = random.uniform(-math.pi, math.pi)
        return (x, y, theta)

    def nearest_node(self, sample_pose):
        """Exact nearest by real Dubins path length - not a Euclidean
        approximation."""
        best_node, best_dist, best_path = None, float('inf'), None
        for n in self.nodes:
            dpath = shortest_dubins_path(n.pose, sample_pose, self.turning_radius)
            if dpath is None:
                continue
            if dpath.total_length < best_dist:
                best_dist, best_node, best_path = dpath.total_length, n, dpath
        return best_node, best_path

    def steer(self, from_node, dubins_path):
        travel_dist = min(self.step_size, dubins_path.total_length)
        new_pose = pose_after_distance(from_node.pose, dubins_path, travel_dist)
        return new_pose, travel_dist

    def near_nodes(self, pose):
        """Nodes within search_radius, measured by exact Dubins distance
        FROM each candidate node TO pose (direction matters for Dubins)."""
        result = []
        for n in self.nodes:
            dpath = shortest_dubins_path(n.pose, pose, self.turning_radius)
            if dpath is not None and dpath.total_length <= self.search_radius:
                result.append((n, dpath))
        return result

    def plan(self):
        for _ in range(self.max_iterations):
            sample = self.random_sample()
            nearest, nearest_path = self.nearest_node(sample)
            if nearest is None:
                continue

            new_pose, travel_dist = self.steer(nearest, nearest_path)

            if not path_collision_free(nearest.pose, nearest_path, travel_dist, self.obstacles):
                continue

            neighbors = self.near_nodes(new_pose)
            best_parent, best_cost = nearest, nearest.cost + travel_dist

            for n, dpath in neighbors:
                if dpath.total_length > self.step_size + 1e-6:
                    continue  # only connect via a single valid steer-length hop
                if not path_collision_free(n.pose, dpath, dpath.total_length, self.obstacles):
                    continue
                candidate_cost = n.cost + dpath.total_length
                if candidate_cost < best_cost:
                    best_parent, best_cost = n, candidate_cost

            new_node = DubinsNode(new_pose, parent=best_parent, cost=best_cost)
            self.nodes.append(new_node)

            for n, _old_path in neighbors:
                if n is best_parent:
                    continue
                rewire_path = shortest_dubins_path(new_pose, n.pose, self.turning_radius)
                if rewire_path is None or rewire_path.total_length > self.step_size + 1e-6:
                    continue
                if not path_collision_free(new_pose, rewire_path, rewire_path.total_length, self.obstacles):
                    continue
                candidate_cost = new_node.cost + rewire_path.total_length
                if candidate_cost < n.cost:
                    n.parent, n.cost = new_node, candidate_cost

            goal_check_path = shortest_dubins_path(new_pose, self.goal_pose, self.turning_radius)
            if goal_check_path is not None and goal_check_path.total_length <= self.goal_tolerance:
                if self.goal_node is None or new_node.cost < self.goal_node.cost:
                    self.goal_node = new_node

        if self.goal_node is None:
            self.connect_best_node_to_goal()

        return self.extract_path()

    def connect_best_node_to_goal(self):
        """Fallback: find whichever tree node has the cheapest valid
        Dubins connection to the goal, even if it never satisfied the
        strict in-loop tolerance - see module docstring."""
        best_node, best_path, best_cost = None, None, float('inf')
        for n in self.nodes:
            dpath = shortest_dubins_path(n.pose, self.goal_pose, self.turning_radius)
            if dpath is None:
                continue
            if not path_collision_free(n.pose, dpath, dpath.total_length, self.obstacles):
                continue
            total_cost = n.cost + dpath.total_length
            if total_cost < best_cost:
                best_cost, best_node, best_path = total_cost, n, dpath

        if best_node is not None:
            self.goal_node = DubinsNode(self.goal_pose, parent=best_node, cost=best_cost)
            self.nodes.append(self.goal_node)

    def extract_path(self):
        if self.goal_node is None:
            return None
        chain = []
        node = self.goal_node
        while node is not None:
            chain.append(node.pose)
            node = node.parent
        chain.reverse()
        return chain


class DubinsRRTStarNode(Node):
    def __init__(self):
        super().__init__('dubins_rrt_star_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.path_publisher = self.create_publisher(Path, '/viz/dubins_path', qos)
        self.obstacle_publisher = self.create_publisher(MarkerArray, '/viz/dubins_obstacles', qos)

        self.cruise_altitude = 30.0  # meters, fixed altitude for this 2D planner

        start = (0.0, 0.0, 0.0)
        goal = (20.0, 15.0, math.pi / 2)

        self.obstacles = [
            CircleObstacle(8.0, 5.0, radius=3.0),
            CircleObstacle(13.0, 10.0, radius=2.5),
        ]

        bounds = ((-5.0, 25.0), (-5.0, 25.0))

        self.get_logger().info('Planning Dubins-RRT* path...')
        planner = DubinsRRTStar(
            start=start, goal=goal, obstacles=self.obstacles, bounds=bounds,
            turning_radius=3.0, step_size=4.0, goal_sample_rate=0.2,
            search_radius=8.0, max_iterations=4000, goal_tolerance=3.0,
        )
        self.final_path = planner.plan()
        self.planner = planner
        self.get_logger().info(f'Tree grew to {len(planner.nodes)} nodes')

        if self.final_path is None:
            self.get_logger().error('Dubins-RRT* FAILED to find a path.')
        else:
            self.get_logger().info(
                f'Path found: {len(self.final_path)} waypoints, '
                f'cost={planner.goal_node.cost:.2f}m'
            )

        self.timer = self.create_timer(2.0, self.publish_everything)
        self.published = False

    def publish_everything(self):
        if self.published:
            return
        self.publish_obstacles()
        if self.final_path is not None:
            self.publish_path()
        self.published = True

    def publish_obstacles(self):
        markers = MarkerArray()
        for i, obs in enumerate(self.obstacles):
            markers.markers.append(obs.marker(i, self.cruise_altitude))
        self.obstacle_publisher.publish(markers)

    def publish_path(self):
        """Densely samples the FULL geometric Dubins path (arcs and all)
        between each consecutive node pose pair, so the visualized path
        shows real curves, not straight lines between RRT nodes."""
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        for i in range(len(self.final_path) - 1):
            pose_a, pose_b = self.final_path[i], self.final_path[i + 1]
            dpath = shortest_dubins_path(pose_a, pose_b, self.planner.turning_radius)
            points = sample_dubins_path(pose_a, dpath, num_points=30)
            for (x, y, _theta) in points:
                ex, ey = ned_to_enu_2d(x, y)
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = path_msg.header.stamp
                pose.pose.position.x = ex
                pose.pose.position.y = ey
                pose.pose.position.z = -self.cruise_altitude
                pose.pose.orientation.w = 1.0
                path_msg.poses.append(pose)

        self.path_publisher.publish(path_msg)
        self.get_logger().info(f'Published visualized path with {len(path_msg.poses)} sampled points')


def main(args=None):
    rclpy.init(args=args)
    node = DubinsRRTStarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
