#!/usr/bin/env python3
"""ROS 2 / RViz2 visualization for the multi-agent mission.

This file is the ONLY ROS-dependent file in this track - mission.py,
swarm_optimizer.py, and moving_obstacles.py are pure Python + CasADi and
can be run, tested, and understood entirely independently of ROS 2 (see
the mocked unit tests in tests/). This node solves the mission once
(blocking, with progress logged), then replays the pre-computed result
smoothly - there is no live re-solving during playback.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

from fixed_wing_autonomy.aircraft_dynamics import AircraftParameters  # from the fixed-wing track
from multi_agent_mission.mission import SimpleMission

G = 9.81
FINE_DT = 0.1

VEHICLE_COLORS = [
    (0.2, 0.9, 0.9),   # lead - cyan
    (1.0, 0.6, 0.0),   # hunter1 - orange
    (0.7, 0.3, 1.0),   # hunter2 - purple
]


def ned_to_enu(x, y, z):
    """PX4/aircraft dynamics use NED (North-East-Down); RViz/ROS use ENU
    (East-North-Up). Every published point needs this conversion."""
    return (y, x, -z)


def densify_trajectory(traj, controls, total_time, substeps=6):
    """Re-integrates the SAME point-mass dynamics the optimizer used,
    holding each interval's already-solved control constant across it -
    reconstructs the true smooth curve between the coarse solved nodes,
    purely for display. Never changes the solve or its result."""
    if len(traj) < 2 or not controls:
        return traj
    dt_coarse = total_time / (len(traj) - 1)
    dt_fine = dt_coarse / substeps
    dense = [traj[0]]
    state = list(traj[0])

    for k in range(len(controls)):
        bank, climb, accel = controls[k]

        def deriv(s):
            vv = s[4]
            vv_safe = max(vv, 0.5)
            turn_rate = G * math.tan(bank) / vv_safe
            return [vv * math.cos(s[3]), vv * math.sin(s[3]), climb, turn_rate, accel]

        for _ in range(substeps):
            k1 = deriv(state)
            s2 = [state[i] + dt_fine / 2 * k1[i] for i in range(5)]
            k2 = deriv(s2)
            s3 = [state[i] + dt_fine / 2 * k2[i] for i in range(5)]
            k3 = deriv(s3)
            s4 = [state[i] + dt_fine * k3[i] for i in range(5)]
            k4 = deriv(s4)
            state = [state[i] + dt_fine / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) for i in range(5)]
            dense.append(tuple(state))

    return dense


class MultiAgentMissionNode(Node):
    def __init__(self):
        super().__init__('multi_agent_mission_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.aircraft_pub = self.create_publisher(MarkerArray, '/viz/mission_aircraft', qos)
        self.trail_pub = self.create_publisher(MarkerArray, '/viz/mission_trails', qos)
        self.waypoint_pub = self.create_publisher(MarkerArray, '/viz/mission_waypoints', qos)
        self.route_pub = self.create_publisher(MarkerArray, '/viz/mission_lead_route', qos)
        self.hud_pub = self.create_publisher(MarkerArray, '/viz/mission_hud', qos)

        params = AircraftParameters(
            cruise_speed=16.0, min_speed=11.0, max_speed=22.0,
            max_bank_deg=40.0, max_climb_rate=3.0, max_descent_rate=4.0,
            max_accel=1.5, max_decel=2.0,
            mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
            c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
        )
        self.base_point = (0.0, 0.0, -30.0)
        self.mission = SimpleMission(params, base_point=self.base_point)

        self.get_logger().info('=== Solving full mission (one-shot, no live replanning) ===')
        result = self.mission.solve(log=lambda m: self.get_logger().info(m))

        if not result['success']:
            self.get_logger().error(f"*** MISSION SOLVE FAILED: {result.get('error')} ***")
            self.frames = []
        else:
            self.get_logger().info(f"=== Mission solved: total_time={result['total_time']:.1f}s. Generating frames... ===")
            self.frames = self.mission.generate_frames(densify_fn=densify_trajectory, fine_dt=FINE_DT)
            self.get_logger().info(f'=== {len(self.frames)} frames generated. Starting playback. ===')

        self.frame_index = 0
        if self.frames:
            self.play_timer = self.create_timer(FINE_DT, self.play_tick)

    def play_tick(self):
        if not self.frames:
            return
        if self.frame_index >= len(self.frames):
            self.frame_index = 0  # loop for a continuous demo

        frame = self.frames[self.frame_index]
        self.publish_aircraft(frame)
        self.publish_trails(frame)
        self.publish_waypoints(frame)
        self.publish_lead_route()
        self.publish_hud(frame)
        self.frame_index += 1

    def publish_lead_route(self):
        markers = MarkerArray()
        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'mission_lead_route'
        m.id = 0
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.8
        m.color.r, m.color.g, m.color.b, m.color.a = 0.5, 0.5, 0.9, 0.4
        for wp in self.mission.lead_route_points():
            ex, ey, ez = ned_to_enu(wp[0], wp[1], wp[2])
            m.points.append(Point(x=ex, y=ey, z=ez))
        markers.markers.append(m)
        self.route_pub.publish(markers)

    def publish_hud(self, frame):
        markers = MarkerArray()
        ex, ey, ez = ned_to_enu(self.base_point[0], self.base_point[1], self.base_point[2])

        sep = frame['live_min_separation']
        sep_str = f'{sep:.1f}m' if sep != float('inf') else 'n/a'
        energy_line = ''
        ec = self.mission.energy_comparison
        if ec and ec.get('success'):
            energy_line = f"\nFormation energy (this flight): {ec['percent_saved']:.1f}% saved"

        text = (
            f"MISSION TIME: {frame['sim_time']:.1f}s\n"
            f"Targets revealed: {sum(1 for w in frame['waypoints'] if w['revealed'])}/{len(frame['waypoints'])}\n"
            f"Live separation: {sep_str} (min required: {self.mission.min_separation:.1f}m)"
            f"{energy_line}"
        )

        m = Marker()
        m.header.frame_id = 'map'
        m.ns = 'mission_hud'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = ex, ey + 100.0, 50.0
        m.pose.orientation.w = 1.0
        m.scale.z = 6.0
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        m.text = text
        markers.markers.append(m)
        self.hud_pub.publish(markers)

    def publish_aircraft(self, frame):
        markers = MarkerArray()
        for vi, (name, state) in enumerate(frame['vehicles']):
            ex, ey, ez = ned_to_enu(state[0], state[1], state[2])
            color = VEHICLE_COLORS[vi % len(VEHICLE_COLORS)]

            m = Marker()
            m.header.frame_id = 'map'
            m.ns = 'mission_aircraft'
            m.id = vi
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ex, ey, ez
            enu_heading = math.atan2(math.cos(state[3]), math.sin(state[3]))
            m.pose.orientation.z = math.sin(enu_heading / 2.0)
            m.pose.orientation.w = math.cos(enu_heading / 2.0)
            m.scale.x, m.scale.y, m.scale.z = 14.0, 3.5, 3.5
            m.color.r, m.color.g, m.color.b, m.color.a = *color, 1.0
            markers.markers.append(m)

            label = Marker()
            label.header.frame_id = 'map'
            label.ns = 'mission_aircraft_labels'
            label.id = vi
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x, label.pose.position.y, label.pose.position.z = ex, ey, ez + 8.0
            label.pose.orientation.w = 1.0
            label.scale.z = 4.0
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'{name} v={state[4]:.1f}'
            markers.markers.append(label)
        self.aircraft_pub.publish(markers)

    def publish_trails(self, frame):
        markers = MarkerArray()
        sim_time = frame['sim_time']
        for vi, (name, state) in enumerate(frame['vehicles']):
            trail = [f['vehicles'][vi][1] for f in self.frames if f['sim_time'] <= sim_time]
            color = VEHICLE_COLORS[vi % len(VEHICLE_COLORS)]
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = 'mission_trails'
            m.id = vi
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 2.0
            m.color.r, m.color.g, m.color.b, m.color.a = *color, 0.9
            for s in trail:
                ex, ey, ez = ned_to_enu(s[0], s[1], s[2])
                m.points.append(Point(x=ex, y=ey, z=ez))
            markers.markers.append(m)
        self.trail_pub.publish(markers)

    def publish_waypoints(self, frame):
        markers = MarkerArray()
        for i, w in enumerate(frame['waypoints']):
            ex, ey, ez = ned_to_enu(w['pos'][0], w['pos'][1], w['pos'][2])
            m = Marker()
            m.header.frame_id = 'map'
            m.ns = 'mission_waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ex, ey, ez
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 6.0
            if w['revealed']:
                m.color.r, m.color.g, m.color.b = 0.1, 1.0, 0.1
            else:
                m.color.r, m.color.g, m.color.b = 0.4, 0.4, 0.4
            m.color.a = 0.6
            markers.markers.append(m)
        self.waypoint_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = MultiAgentMissionNode()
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
