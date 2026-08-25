#!/usr/bin/env python3
"""LQR (Linear Quadratic Regulator) outer-loop position controller.

Scoping note, worth stating explicitly: "replacing PX4's controller" has
two very different meanings. FULL replacement (computing raw motor
thrust, bypassing PX4's attitude/rate controllers) requires modeling
full 6-DOF rigid-body dynamics and motor mixing - a multi-week project
even for professionals. This implements the OUTER-LOOP replacement
instead: this node computes the position/velocity control law (the
actual "what should the aircraft do" decision), while PX4's own inner-
loop attitude/rate controllers still handle physical actuation. This is
the standard, real architecture used in actual drone research - PX4's
offboard mode with acceleration setpoints exists specifically to support
exactly this pattern.

Each axis is modeled as a double integrator: state x = [position,
velocity], input u = acceleration. LQR finds the feedback gain K that
minimizes integral(x^T Q x + u^T R u) dt via the Continuous Algebraic
Riccati Equation, then the control law is simply u = -K(x - x_ref).
"""

import numpy as np
from scipy.linalg import solve_continuous_are

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleStatus,
    VehicleLocalPosition,
)


def quintic_profile(tau):
    tau = max(0.0, min(1.0, tau))
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    s_dot = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
    return s, s_dot


def ned_to_enu(x, y, z):
    return (y, x, -z)


def compute_lqr_gain(q_pos, q_vel, r_effort):
    """Double-integrator LQR gain, shared across x/y/z axes.
    q_pos: penalty on position error (higher = snappier tracking)
    q_vel: penalty on velocity error (higher = damps oscillation faster)
    r_effort: penalty on control effort/acceleration (higher = gentler)
    """
    A = np.array([[0.0, 1.0],
                  [0.0, 0.0]])
    B = np.array([[0.0],
                  [1.0]])
    Q = np.diag([q_pos, q_vel])
    R = np.array([[r_effort]])

    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.inv(R) @ B.T @ P   # shape (1, 2): [Kp, Kd]
    return K.flatten()


class LQRController(Node):
    def __init__(self):
        super().__init__('lqr_controller_node')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        waypoint_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_control_mode_publisher = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', px4_qos)
        self.trajectory_setpoint_publisher = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', px4_qos)
        self.vehicle_command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', px4_qos)
        self.path_publisher = self.create_publisher(
            Path, '/viz/lqr_flown_path', path_qos)

        self.status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v4',
            self.vehicle_status_callback, px4_qos)
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback, px4_qos)
        self.waypoint_sub = self.create_subscription(
            Float64MultiArray, '/mission/waypoints',
            self.waypoints_callback, waypoint_qos)

        # --- LQR tuning knobs ---
        self.Kp, self.Kd = compute_lqr_gain(q_pos=4.0, q_vel=2.0, r_effort=1.0)
        self.get_logger().info(f'LQR gains computed: Kp={self.Kp:.3f}, Kd={self.Kd:.3f}')

        self.accel_limit = 4.0  # m/s^2, safety clamp on commanded acceleration

        self.offboard_setpoint_counter = 0
        self.has_armed = False
        self.vehicle_status = VehicleStatus()
        self.current_position = None
        self.current_velocity = None

        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = -5.0

        self.mission_state = 'ARMING'
        self.waypoints = []
        self.segment_index = 0
        self.segment_source = None
        self.segment_start_time = None

        self.flown_path = Path()
        self.flown_path.header.frame_id = 'map'
        self.path_point_counter = 0

        self.timer = self.create_timer(0.1, self.timer_callback)

    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def local_position_callback(self, msg):
        self.current_position = [msg.x, msg.y, msg.z]
        self.current_velocity = [msg.vx, msg.vy, msg.vz]

    def waypoints_callback(self, msg):
        if self.waypoints:
            return
        flat = msg.data
        self.waypoints = [tuple(flat[i:i + 4]) for i in range(0, len(flat), 4)]
        self.get_logger().info(f'Received {len(self.waypoints)} waypoints')

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arm command sent')

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Switching to offboard mode')

    def land(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info('Land command sent')

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_publisher.publish(msg)

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = False
        msg.acceleration = True     # we command acceleration, not position
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_acceleration_setpoint(self, accel):
        msg = TrajectorySetpoint()
        nan = float('nan')
        msg.position = [nan, nan, nan]   # tell PX4 to ignore
        msg.velocity = [nan, nan, nan]   # tell PX4 to ignore
        msg.acceleration = [accel[0], accel[1], accel[2]]
        msg.yaw = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_publisher.publish(msg)

    def publish_flown_path(self):
        if self.current_position is None:
            return
        ex, ey, ez = ned_to_enu(*self.current_position)

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = ex
        pose.pose.position.y = ey
        pose.pose.position.z = ez
        pose.pose.orientation.w = 1.0

        self.flown_path.header.stamp = pose.header.stamp
        self.flown_path.poses.append(pose)
        if len(self.flown_path.poses) > 5000:
            self.flown_path.poses.pop(0)
        self.path_publisher.publish(self.flown_path)

    def lqr_accel(self, pos_err, vel_err):
        """u = -(Kp * pos_err + Kd * vel_err), per axis, clamped."""
        u = -(self.Kp * pos_err + self.Kd * vel_err)
        return max(-self.accel_limit, min(self.accel_limit, u))

    def timer_callback(self):
        if self.current_position is None:
            return

        if self.offboard_setpoint_counter % 10 == 0:
            self.get_logger().info(
                f'[{self.mission_state}] Pos: '
                f'x={self.current_position[0]:.2f} '
                f'y={self.current_position[1]:.2f} '
                f'z={self.current_position[2]:.2f}'
            )

        self.publish_offboard_control_mode()

        if self.path_point_counter % 2 == 0:
            self.publish_flown_path()
        self.path_point_counter += 1

        if self.mission_state == 'ARMING':
            ref_pos = (self.target_x, self.target_y, self.target_z)
            ref_vel = (0.0, 0.0, 0.0)
            self.apply_lqr_and_publish(ref_pos, ref_vel)

            if self.offboard_setpoint_counter == 10 and not self.has_armed:
                self.engage_offboard_mode()
                self.arm()
                self.has_armed = True

            if self.has_armed and self.waypoints:
                self.mission_state = 'FOLLOWING'
                self.segment_index = 0
                self.segment_source = (self.target_x, self.target_y, self.target_z)
                self.segment_start_time = self.get_clock().now()

        elif self.mission_state == 'FOLLOWING':
            self.follow_trajectory()

        elif self.mission_state == 'LANDING':
            pass

        self.offboard_setpoint_counter += 1

    def apply_lqr_and_publish(self, ref_pos, ref_vel):
        pos_err = (
            self.current_position[0] - ref_pos[0],
            self.current_position[1] - ref_pos[1],
            self.current_position[2] - ref_pos[2],
        )
        vel_err = (
            self.current_velocity[0] - ref_vel[0],
            self.current_velocity[1] - ref_vel[1],
            self.current_velocity[2] - ref_vel[2],
        )
        accel = (
            self.lqr_accel(pos_err[0], vel_err[0]),
            self.lqr_accel(pos_err[1], vel_err[1]),
            self.lqr_accel(pos_err[2], vel_err[2]),
        )
        self.publish_acceleration_setpoint(accel)

    def follow_trajectory(self):
        target = self.waypoints[self.segment_index]
        tx, ty, tz, duration = target

        elapsed = (self.get_clock().now() - self.segment_start_time).nanoseconds / 1e9
        tau = min(1.0, elapsed / duration) if duration > 0 else 1.0
        s, s_dot_unscaled = quintic_profile(tau)

        p0 = self.segment_source
        ref_pos = (
            p0[0] + (tx - p0[0]) * s,
            p0[1] + (ty - p0[1]) * s,
            p0[2] + (tz - p0[2]) * s,
        )
        ref_vel = (
            (tx - p0[0]) * s_dot_unscaled / duration if duration > 0 else 0.0,
            (ty - p0[1]) * s_dot_unscaled / duration if duration > 0 else 0.0,
            (tz - p0[2]) * s_dot_unscaled / duration if duration > 0 else 0.0,
        )

        self.apply_lqr_and_publish(ref_pos, ref_vel)

        if tau >= 1.0:
            self.segment_index += 1
            if self.segment_index >= len(self.waypoints):
                self.mission_state = 'LANDING'
                self.land()
                self.get_logger().info('Trajectory complete, landing')
            else:
                self.segment_source = (tx, ty, tz)
                self.segment_start_time = self.get_clock().now()


def main(args=None):
    rclpy.init(args=args)
    node = LQRController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
