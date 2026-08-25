#!/usr/bin/env python3
"""Offboard position/velocity control with quintic (5th-order) minimum-jerk
trajectory following. Subscribes to a waypoint list, follows each segment
with a smooth ease-in/ease-out profile (zero velocity and acceleration at
every waypoint), and feeds forward the computed velocity alongside position
to PX4 - a genuine feedforward-control technique that reduces tracking lag
versus commanding position alone.
"""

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
    VehicleOdometry,
)


def quintic_profile(tau):
    """Flash & Hogan (1985) minimum-jerk polynomial for normalized time
    tau in [0,1]. Returns (s, s_dot_unscaled):
      s:      position blend factor, 0 -> 1
      s_dot:  velocity blend factor BEFORE dividing by segment duration
    Both position and velocity are exactly zero at tau=0 and tau=1,
    which is what produces the smooth ease-in/ease-out motion."""
    tau = max(0.0, min(1.0, tau))
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    s_dot = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
    return s, s_dot


def ned_to_enu(x, y, z):
    """PX4/aircraft dynamics use NED (North-East-Down); RViz/ROS use ENU
    (East-North-Up). Every published visualization point needs this."""
    return (y, x, -z)


class OffboardControl(Node):
    def __init__(self):
        super().__init__('offboard_control_node')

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
            Path, '/viz/flown_path', path_qos)

        self.status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v4',
            self.vehicle_status_callback, px4_qos)
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback, px4_qos)
        self.odometry_sub = self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry',
            self.odometry_callback, px4_qos)
        self.waypoint_sub = self.create_subscription(
            Float64MultiArray, '/mission/waypoints',
            self.waypoints_callback, waypoint_qos)

        # --- State ---
        self.offboard_setpoint_counter = 0
        self.has_armed = False
        self.vehicle_status = VehicleStatus()
        self.current_position = None
        self.current_velocity = None

        # Hover point used before waypoints arrive / while arming
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = -5.0

        # Trajectory-following state machine
        self.mission_state = 'ARMING'  # ARMING -> FOLLOWING -> LANDING
        self.waypoints = []            # list of (x, y, z, duration)
        self.segment_index = 0
        self.segment_source = None
        self.segment_start_time = None

        # Path visualization state
        self.flown_path = Path()
        self.flown_path.header.frame_id = 'map'
        self.path_point_counter = 0

        self.timer = self.create_timer(0.1, self.timer_callback)

    # --- Callbacks ---
    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def local_position_callback(self, msg):
        self.current_position = [msg.x, msg.y, msg.z]
        self.current_velocity = [msg.vx, msg.vy, msg.vz]

    def odometry_callback(self, msg):
        pass  # available for future estimator comparison work

    def waypoints_callback(self, msg):
        if self.waypoints:
            return  # already have a mission loaded, ignore repeats
        flat = msg.data
        self.waypoints = [tuple(flat[i:i + 4]) for i in range(0, len(flat), 4)]
        self.get_logger().info(f'Received {len(self.waypoints)} waypoints')

    # --- PX4 commands ---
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
        msg.position = True
        msg.velocity = True   # feedforward velocity - see quintic profile
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_control_mode_publisher.publish(msg)

    def publish_setpoint(self, pos, vel):
        msg = TrajectorySetpoint()
        msg.position = [pos[0], pos[1], pos[2]]
        msg.velocity = [vel[0], vel[1], vel[2]]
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
            self.flown_path.poses.pop(0)  # cap history on long flights
        self.path_publisher.publish(self.flown_path)

    # --- Main loop ---
    def timer_callback(self):
        if self.current_position is not None and self.offboard_setpoint_counter % 10 == 0:
            self.get_logger().info(
                f'[{self.mission_state}] Pos: '
                f'x={self.current_position[0]:.2f} '
                f'y={self.current_position[1]:.2f} '
                f'z={self.current_position[2]:.2f}'
            )

        self.publish_offboard_control_mode()

        if self.path_point_counter % 2 == 0:  # publish path at 5Hz, not 10Hz
            self.publish_flown_path()
        self.path_point_counter += 1

        if self.mission_state == 'ARMING':
            self.publish_setpoint(
                (self.target_x, self.target_y, self.target_z), (0.0, 0.0, 0.0))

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
            pass  # PX4 owns it now, we just stop commanding setpoints

        self.offboard_setpoint_counter += 1

    def follow_trajectory(self):
        target = self.waypoints[self.segment_index]
        tx, ty, tz, duration = target

        elapsed = (self.get_clock().now() - self.segment_start_time).nanoseconds / 1e9
        tau = min(1.0, elapsed / duration) if duration > 0 else 1.0
        s, s_dot_unscaled = quintic_profile(tau)

        p0 = self.segment_source
        pos = (
            p0[0] + (tx - p0[0]) * s,
            p0[1] + (ty - p0[1]) * s,
            p0[2] + (tz - p0[2]) * s,
        )
        vel = (
            (tx - p0[0]) * s_dot_unscaled / duration if duration > 0 else 0.0,
            (ty - p0[1]) * s_dot_unscaled / duration if duration > 0 else 0.0,
            (tz - p0[2]) * s_dot_unscaled / duration if duration > 0 else 0.0,
        )
        self.publish_setpoint(pos, vel)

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
    node = OffboardControl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
