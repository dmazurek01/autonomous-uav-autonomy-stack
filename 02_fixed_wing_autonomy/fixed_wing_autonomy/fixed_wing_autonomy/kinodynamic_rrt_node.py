#!/usr/bin/env python3
"""Kinodynamic RRT: unlike Dubins-RRT*, this respects the FULL aircraft
state (position, heading, AND speed) and real physical limits (turn
rate, climb rate, acceleration, stall) simultaneously.

An important distinction: this is RRT with random control-primitive
sampling, NOT RRT* - true RRT* rewiring requires solving a two-point
boundary value problem, which has a closed-form answer for Dubins (fixed
speed) but generally does not for this dynamics model (variable speed,
bank, and climb together). This trades the asymptotic-optimality
guarantee for the ability to respect real speed/climb/turn-rate limits
jointly. Real research-grade solutions to this exist (e.g. SST* - Stable
Sparse RRT) but are a significant further step up in complexity.

Mission structure: a closed-loop racetrack (base -> gate1 -> gate2 ->
gate3 -> base), replanned fresh every lap, running indefinitely.
"""

import math
import random

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray

from fixed_wing_autonomy.aircraft_dynamics import (
    AircraftParameters,
    KinodynamicState,
    simulate_primitive,
    generate_control_primitives,
)


def ned_to_enu(x, y, z):
    return (y, x, -z)


class CircleObstacle:
    def __init__(self, x, y, radius):
        self.x = x
        self.y = y
        self.radius = radius

    def point_in_collision(self, x, y, z):
        return math.hypot(x - self.x, y - self.y) <= self.radius

    def marker(self, marker_id):
        ex, ey, _ = ned_to_enu(self.x, self.y, -40.0)
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'kino_obstacles'
        m.id = marker_id
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = ex
        m.pose.position.y = ey
        m.pose.position.z = 20.0
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = self.radius * 2
        m.scale.z = 40.0
        m.color.r, m.color.g, m.color.b, m.color.a = 0.8, 0.1, 0.1, 0.3
        return m


class Gate:
    """A required pass-through pose: position + desired heading."""

    def __init__(self, x, y, z, heading_deg, tolerance=6.0):
        self.x = x
        self.y = y
        self.z = z
        self.heading = math.radians(heading_deg)
        self.tolerance = tolerance

    def as_state(self, speed):
        return KinodynamicState(self.x, self.y, self.z, self.heading, speed)

    def markers(self, marker_id_base):
        markers = []
        ex, ey, ez = ned_to_enu(self.x, self.y, self.z)

        ring = Marker()
        ring.header.frame_id = 'map'
        ring.ns = 'gates'
        ring.id = marker_id_base
        ring.type = Marker.SPHERE
        ring.action = Marker.ADD
        ring.pose.position.x = ex
        ring.pose.position.y = ey
        ring.pose.position.z = ez
        ring.pose.orientation.w = 1.0
        ring.scale.x = ring.scale.y = ring.scale.z = self.tolerance
        ring.color.r, ring.color.g, ring.color.b, ring.color.a = 0.1, 0.9, 0.9, 0.35
        markers.append(ring)

        arrow = Marker()
        arrow.header.frame_id = 'map'
        arrow.ns = 'gate_headings'
        arrow.id = marker_id_base
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.orientation.w = 1.0
        arrow.scale.x = 0.4
        arrow.scale.y = arrow.scale.z = 0.8
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.1, 0.9, 0.9, 1.0
        dx, dy, _ = ned_to_enu(math.cos(self.heading) * 3.0, math.sin(self.heading) * 3.0, 0.0)
        arrow.points = [Point(x=ex, y=ey, z=ez), Point(x=ex + dx, y=ey + dy, z=ez)]
        markers.append(arrow)

        return markers


def samples_collision_free(samples, obstacles):
    for s in samples:
        for obs in obstacles:
            if obs.point_in_collision(s.x, s.y, s.z):
                return False
    return True


class KinoNode:
    def __init__(self, state, parent=None, cost=0.0):
        self.state = state
        self.parent = parent
        self.cost = cost  # accumulated TIME (seconds), not distance


def state_distance(a, b, heading_weight=2.0, speed_weight=0.5):
    """Weighted distance for nearest-neighbor search: position dominates,
    heading and speed matter but shouldn't dominate the metric."""
    pos_d = math.sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2 + (a.z - b.z) ** 2)
    heading_diff = abs(((a.theta - b.theta) + math.pi) % (2 * math.pi) - math.pi)
    speed_diff = abs(a.v - b.v)
    return pos_d + heading_weight * heading_diff + speed_weight * speed_diff


class KinodynamicRRT:
    def __init__(self, start_state, goal_state, obstacles, bounds, params,
                 primitive_duration=2.0, goal_sample_rate=0.15,
                 max_iterations=1200, goal_tolerance=6.0):
        self.start = KinoNode(start_state)
        self.goal_state = goal_state
        self.obstacles = obstacles
        self.bounds = bounds
        self.params = params
        self.primitive_duration = primitive_duration
        self.goal_sample_rate = goal_sample_rate
        self.max_iterations = max_iterations
        self.goal_tolerance = goal_tolerance

        self.primitives = generate_control_primitives(params)
        self.nodes = [self.start]
        self.goal_node = None

    def random_sample(self):
        if random.random() < self.goal_sample_rate:
            return self.goal_state
        x = random.uniform(*self.bounds[0])
        y = random.uniform(*self.bounds[1])
        z = random.uniform(*self.bounds[2])
        theta = random.uniform(-math.pi, math.pi)
        v = random.uniform(self.params.min_speed, self.params.max_speed)
        return KinodynamicState(x, y, z, theta, v)

    def nearest_node(self, sample):
        dists = [state_distance(n.state, sample) for n in self.nodes]
        return self.nodes[int(min(range(len(dists)), key=lambda i: dists[i]))]

    def extend(self, from_node, sample):
        """Try every control primitive from from_node's state, keep
        whichever resulting state ends up closest to `sample`, is
        collision-free, AND doesn't stall."""
        best_state, best_samples, best_dist = None, None, float('inf')

        for bank, climb, accel in self.primitives:
            end_state, samples, feasible = simulate_primitive(
                from_node.state, self.params, bank, climb, accel,
                self.primitive_duration
            )
            if not feasible:
                continue  # would stall - reject regardless of collision status
            if not samples_collision_free(samples, self.obstacles):
                continue
            d = state_distance(end_state, sample)
            if d < best_dist:
                best_dist, best_state, best_samples = d, end_state, samples

        return best_state, best_samples

    def plan(self):
        for _ in range(self.max_iterations):
            sample = self.random_sample()
            nearest = self.nearest_node(sample)
            new_state, samples = self.extend(nearest, sample)

            if new_state is None:
                continue  # every primitive was infeasible or collided

            new_cost = nearest.cost + self.primitive_duration
            new_node = KinoNode(new_state, parent=nearest, cost=new_cost)
            new_node.edge_samples = samples  # for visualization only
            self.nodes.append(new_node)

            goal_dist = state_distance(new_state, self.goal_state)
            if goal_dist <= self.goal_tolerance:
                if self.goal_node is None or new_node.cost < self.goal_node.cost:
                    self.goal_node = new_node

        if self.goal_node is None:
            self.pick_closest_to_goal()

        return self.extract_path()

    def pick_closest_to_goal(self):
        best, best_dist = None, float('inf')
        for n in self.nodes:
            d = state_distance(n.state, self.goal_state)
            if d < best_dist:
                best_dist, best = d, n
        self.goal_node = best

    def extract_path(self):
        if self.goal_node is None:
            return None
        chain = []
        node = self.goal_node
        while node is not None:
            chain.append(node)
            node = node.parent
        chain.reverse()
        return chain


class KinodynamicRRTNode(Node):
    def __init__(self):
        super().__init__('kinodynamic_rrt_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.path_publisher = self.create_publisher(Path, '/viz/kino_path', qos)
        self.obstacle_publisher = self.create_publisher(MarkerArray, '/viz/kino_obstacles', qos)
        self.gate_publisher = self.create_publisher(MarkerArray, '/viz/kino_gates', qos)
        self.speed_marker_publisher = self.create_publisher(MarkerArray, '/viz/kino_speed_labels', qos)

        self.params = AircraftParameters(
            cruise_speed=18.0, min_speed=12.0, max_speed=25.0,
            max_bank_deg=30.0, max_climb_rate=3.0, max_descent_rate=4.0,
            max_accel=1.5, max_decel=2.0,
            mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
            c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
        )

        cruise_cl = self.params.required_lift_coefficient(self.params.cruise_speed, 0.0)
        self.get_logger().info(
            f'Aircraft: mass={self.params.mass_kg}kg, AR={self.params.aspect_ratio:.2f}, '
            f'Re={self.params.reynolds_number(self.params.cruise_speed):.0f}, '
            f'L/D={self.params.lift_to_drag(cruise_cl):.1f}'
        )

        # --- Course (NED meters) ---
        base = KinodynamicState(0.0, 0.0, -30.0, 0.0, self.params.cruise_speed)

        self.gates = [
            Gate(35.0, 20.0, -35.0, heading_deg=90.0, tolerance=6.0),
            Gate(50.0, 55.0, -45.0, heading_deg=180.0, tolerance=6.0),
            Gate(15.0, 45.0, -30.0, heading_deg=270.0, tolerance=6.0),
        ]

        self.obstacles = [
            CircleObstacle(15.0, 10.0, radius=5.0),
            CircleObstacle(30.0, 35.0, radius=4.0),
            CircleObstacle(45.0, 20.0, radius=4.5),
            CircleObstacle(40.0, 60.0, radius=5.0),
            CircleObstacle(20.0, 55.0, radius=4.0),
            CircleObstacle(5.0, 30.0, radius=3.5),
        ]

        self.bounds = ((-10.0, 65.0), (-10.0, 70.0), (-55.0, -15.0))

        # Closed loop: base -> gate1 -> gate2 -> gate3 -> base, repeats forever
        self.course_targets = [g.as_state(self.params.cruise_speed) for g in self.gates] + [base]
        self.current_state = base
        self.lap_count = 0
        self.next_lap_timer = None

        self.publish_static_markers()
        self.run_lap()

    def publish_static_markers(self):
        obs_markers = MarkerArray()
        for i, obs in enumerate(self.obstacles):
            obs_markers.markers.append(obs.marker(i))
        self.obstacle_publisher.publish(obs_markers)

        gate_markers = MarkerArray()
        for i, gate in enumerate(self.gates):
            gate_markers.markers.extend(gate.markers(i))
        self.gate_publisher.publish(gate_markers)

    def plan_leg(self, start_state, goal_state, leg_name):
        self.get_logger().info(f'Planning leg {leg_name}...')
        planner = KinodynamicRRT(
            start_state, goal_state, self.obstacles, self.bounds, self.params,
            primitive_duration=2.0, goal_sample_rate=0.15,
            max_iterations=1200, goal_tolerance=6.0,
        )
        chain = planner.plan()
        dist_to_goal = state_distance(chain[-1].state, goal_state)
        self.get_logger().info(
            f'Leg {leg_name}: {len(chain)} nodes, tree={len(planner.nodes)}, '
            f'time={chain[-1].cost:.1f}s, final_dist_to_target={dist_to_goal:.1f}'
        )
        return chain

    def run_lap(self):
        self.lap_count += 1
        self.get_logger().info(f'=== Starting lap {self.lap_count} ===')

        full_chain = []
        current_start = self.current_state

        for i, target_state in enumerate(self.course_targets):
            leg_chain = self.plan_leg(current_start, target_state, f'{self.lap_count}.{i + 1}')
            if full_chain:
                full_chain.extend(leg_chain[1:])
            else:
                full_chain.extend(leg_chain)
            current_start = leg_chain[-1].state

        self.current_state = current_start
        self.get_logger().info(f'=== Lap {self.lap_count} complete: {len(full_chain)} total nodes ===')

        self.publish_path(full_chain)
        self.schedule_next_lap()

    def schedule_next_lap(self):
        if self.next_lap_timer is not None:
            self.next_lap_timer.cancel()
        self.next_lap_timer = self.create_timer(1.0, self._next_lap_trigger)

    def _next_lap_trigger(self):
        self.next_lap_timer.cancel()
        self.run_lap()

    def publish_path(self, chain):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        speed_markers = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        speed_markers.markers.append(delete_all)

        marker_id = 0
        for node in chain:
            samples = getattr(node, 'edge_samples', None)
            if samples is None:
                continue
            for s in samples:
                ex, ey, ez = ned_to_enu(s.x, s.y, s.z)
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = path_msg.header.stamp
                pose.pose.position.x = ex
                pose.pose.position.y = ey
                pose.pose.position.z = ez
                pose.pose.orientation.w = 1.0
                path_msg.poses.append(pose)

            last = samples[-1]
            ex, ey, ez = ned_to_enu(last.x, last.y, last.z)
            label = Marker()
            label.header.frame_id = 'map'
            label.ns = 'kino_speed'
            label.id = marker_id
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = ex
            label.pose.position.y = ey
            label.pose.position.z = ez + 1.5
            label.pose.orientation.w = 1.0
            label.scale.z = 1.0
            label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 0.0, 1.0
            label.text = f'{last.v:.1f} m/s'
            speed_markers.markers.append(label)
            marker_id += 1

        self.path_publisher.publish(path_msg)
        self.speed_marker_publisher.publish(speed_markers)
        self.get_logger().info(f'Published lap {self.lap_count} path with {len(path_msg.poses)} points')


def main(args=None):
    rclpy.init(args=args)
    node = KinodynamicRRTNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
