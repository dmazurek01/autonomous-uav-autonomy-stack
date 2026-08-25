#!/usr/bin/env python3
"""Linear (constant-velocity) Kalman Filter, validated against PX4's own
EKF2 position estimate used as a stand-in for ground truth.

Validation method: synthetically corrupt PX4's real estimate with
Gaussian noise (simulating a noisy raw sensor), run this filter on the
noisy data, and confirm it recovers a result closer to the true signal
than the noisy measurement alone. This is a standard, legitimate way to
validate a filter implementation before it ever sees real noisy hardware.

Filter theory: alternates PREDICT (propagate state via the motion model,
uncertainty grows) and UPDATE (correct using a new noisy measurement,
uncertainty shrinks), weighted by the Kalman gain - a real-time-computed
trust ratio between the motion model and the sensor.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from px4_msgs.msg import VehicleLocalPosition


def ned_to_enu(x, y, z):
    return (y, x, -z)


class Axis1DKalmanFilter:
    """Constant-velocity 1D Kalman filter. State = [position, velocity]."""

    def __init__(self, process_noise_std, measurement_noise_std):
        self.x = np.zeros((2, 1))          # state: [pos, vel]
        self.P = np.eye(2) * 1.0           # initial uncertainty
        self.q_std = process_noise_std
        self.r = measurement_noise_std ** 2
        self.H = np.array([[1.0, 0.0]])    # we only measure position

    def predict(self, dt):
        F = np.array([[1.0, dt],
                      [0.0, 1.0]])
        # Discrete white-noise-acceleration process noise model
        q = self.q_std ** 2
        Q = np.array([[dt**4 / 4, dt**3 / 2],
                      [dt**3 / 2, dt**2]]) * q

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, measurement):
        z = np.array([[measurement]])
        y = z - self.H @ self.x                       # innovation
        S = self.H @ self.P @ self.H.T + self.r        # innovation covariance
        K = self.P @ self.H.T @ np.linalg.inv(S)       # Kalman gain

        self.x = self.x + K @ y
        self.P = (np.eye(2) - K @ self.H) @ self.P

    @property
    def position(self):
        return float(self.x[0, 0])

    @property
    def velocity(self):
        return float(self.x[1, 0])


class KalmanFilterNode(Node):
    def __init__(self):
        super().__init__('kalman_filter_node')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        path_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback, px4_qos)

        self.true_path_pub = self.create_publisher(Path, '/viz/true_path', path_qos)
        self.noisy_path_pub = self.create_publisher(Path, '/viz/noisy_path', path_qos)
        self.kf_path_pub = self.create_publisher(Path, '/viz/kf_estimate_path', path_qos)

        # Synthetic sensor noise (meters, std dev) - simulates a "bad GPS".
        # This is an intentional, controlled demo value, not a bug - raise
        # or lower it to make the filter's correction more/less dramatic.
        self.measurement_noise_std = 0.5
        self.process_noise_std = 0.3  # how much we trust the motion model

        self.kf_x = Axis1DKalmanFilter(self.process_noise_std, self.measurement_noise_std)
        self.kf_y = Axis1DKalmanFilter(self.process_noise_std, self.measurement_noise_std)
        self.kf_z = Axis1DKalmanFilter(self.process_noise_std, self.measurement_noise_std)

        self.true_path = Path()
        self.true_path.header.frame_id = 'map'
        self.noisy_path = Path()
        self.noisy_path.header.frame_id = 'map'
        self.kf_path = Path()
        self.kf_path.header.frame_id = 'map'

        self.last_time = None
        self.log_counter = 0

    def local_position_callback(self, msg):
        now = self.get_clock().now()
        if self.last_time is None:
            dt = 0.02
        else:
            dt = (now - self.last_time).nanoseconds / 1e9
            dt = max(dt, 1e-3)
        self.last_time = now

        true_x, true_y, true_z = msg.x, msg.y, msg.z

        noisy_x = true_x + np.random.normal(0, self.measurement_noise_std)
        noisy_y = true_y + np.random.normal(0, self.measurement_noise_std)
        noisy_z = true_z + np.random.normal(0, self.measurement_noise_std)

        self.kf_x.predict(dt)
        self.kf_x.update(noisy_x)
        self.kf_y.predict(dt)
        self.kf_y.update(noisy_y)
        self.kf_z.predict(dt)
        self.kf_z.update(noisy_z)

        kf_x, kf_y, kf_z = self.kf_x.position, self.kf_y.position, self.kf_z.position

        if self.log_counter % 20 == 0:
            err_before = np.sqrt((noisy_x - true_x)**2 + (noisy_y - true_y)**2 + (noisy_z - true_z)**2)
            err_after = np.sqrt((kf_x - true_x)**2 + (kf_y - true_y)**2 + (kf_z - true_z)**2)
            self.get_logger().info(
                f'Noisy error: {err_before:.3f}m | KF error: {err_after:.3f}m'
            )
        self.log_counter += 1

        stamp = now.to_msg()
        self._append_and_publish(self.true_path, self.true_path_pub, true_x, true_y, true_z, stamp)
        self._append_and_publish(self.noisy_path, self.noisy_path_pub, noisy_x, noisy_y, noisy_z, stamp)
        self._append_and_publish(self.kf_path, self.kf_path_pub, kf_x, kf_y, kf_z, stamp)

    def _append_and_publish(self, path_msg, publisher, x, y, z, stamp):
        ex, ey, ez = ned_to_enu(x, y, z)
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = stamp
        pose.pose.position.x = ex
        pose.pose.position.y = ey
        pose.pose.position.z = ez
        pose.pose.orientation.w = 1.0

        path_msg.header.stamp = stamp
        path_msg.poses.append(pose)
        if len(path_msg.poses) > 3000:
            path_msg.poses.pop(0)
        publisher.publish(path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = KalmanFilterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
