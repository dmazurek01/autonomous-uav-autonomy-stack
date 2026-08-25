#!/usr/bin/env python3
"""Extended Kalman Filter using the CTRV (Constant Turn Rate and Velocity)
motion model - state = [x, y, v, theta, omega].

Unlike the linear Kalman Filter's constant-velocity model, CTRV is
genuinely nonlinear (the process model involves sin/cos of the evolving
heading), so there's no single fixed transition matrix - instead, the
Jacobian of the nonlinear process model is recomputed and linearized
around the CURRENT state estimate at every single timestep.

A real, honest finding from validating this against the linear KF: CTRV
tracks turns better (it explicitly models heading/turn-rate), but
performs WORSE than the simple linear KF during hover/near-zero-velocity
conditions. As v -> 0, nearly every Jacobian term involving heading is
scaled by v, so position measurements stop constraining heading at all
and the heading estimate can drift freely. This is a known, real
limitation of CTRV-style models (designed for vehicles that are almost
always moving, like cars) - not a bug in this implementation.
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


def ctrv_predict(state, dt):
    """Nonlinear CTRV process model. state = [x, y, v, theta, omega]."""
    x, y, v, theta, omega = state.flatten()

    if abs(omega) > 1e-4:
        x_new = x + (v / omega) * (np.sin(theta + omega * dt) - np.sin(theta))
        y_new = y + (v / omega) * (-np.cos(theta + omega * dt) + np.cos(theta))
    else:
        x_new = x + v * np.cos(theta) * dt
        y_new = y + v * np.sin(theta) * dt

    theta_new = theta + omega * dt
    return np.array([[x_new], [y_new], [v], [theta_new], [omega]])


def ctrv_jacobian(state, dt):
    """Jacobian of the CTRV process model, evaluated at the current
    state - this is what stands in for a fixed F matrix in the EKF's
    predict step, since CTRV has no single linear transition matrix."""
    x, y, v, theta, omega = state.flatten()
    F = np.eye(5)

    if abs(omega) > 1e-4:
        F[0, 2] = (np.sin(theta + omega * dt) - np.sin(theta)) / omega
        F[0, 3] = (v / omega) * (np.cos(theta + omega * dt) - np.cos(theta))
        F[0, 4] = (v * dt * np.cos(theta + omega * dt)) / omega - \
                  (v * (np.sin(theta + omega * dt) - np.sin(theta))) / (omega ** 2)

        F[1, 2] = (-np.cos(theta + omega * dt) + np.cos(theta)) / omega
        F[1, 3] = (v / omega) * (np.sin(theta + omega * dt) - np.sin(theta))
        F[1, 4] = (v * dt * np.sin(theta + omega * dt)) / omega - \
                  (v * (-np.cos(theta + omega * dt) + np.cos(theta))) / (omega ** 2)
    else:
        F[0, 2] = np.cos(theta) * dt
        F[0, 3] = -v * np.sin(theta) * dt
        F[1, 2] = np.sin(theta) * dt
        F[1, 3] = v * np.cos(theta) * dt

    F[3, 4] = dt
    return F


class ExtendedKalmanFilter:
    """CTRV Extended Kalman Filter. State = [x, y, v, theta, omega]."""

    def __init__(self, process_noise_std, measurement_noise_std):
        self.x = np.zeros((5, 1))
        self.P = np.eye(5) * 1.0
        self.q_std = process_noise_std
        self.r = measurement_noise_std ** 2

        # We only measure position (x, y) directly
        self.H = np.array([
            [1.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0, 0.0],
        ])
        self.R = np.eye(2) * self.r
        self.initialized = False

    def initialize(self, x, y):
        self.x = np.array([[x], [y], [0.0], [0.0], [0.0]])
        self.P = np.eye(5) * 1.0
        self.initialized = True

    def predict(self, dt):
        F_jac = ctrv_jacobian(self.x, dt)
        self.x = ctrv_predict(self.x, dt)

        q = self.q_std ** 2
        Q = np.eye(5) * q
        self.P = F_jac @ self.P @ F_jac.T + Q

    def update(self, meas_x, meas_y):
        z = np.array([[meas_x], [meas_y]])
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.P = (np.eye(5) - K @ self.H) @ self.P

    @property
    def position(self):
        return float(self.x[0, 0]), float(self.x[1, 0])


class EKFNode(Node):
    def __init__(self):
        super().__init__('ekf_node')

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

        self.true_path_pub = self.create_publisher(Path, '/viz/ekf_true_path', path_qos)
        self.noisy_path_pub = self.create_publisher(Path, '/viz/ekf_noisy_path', path_qos)
        self.ekf_path_pub = self.create_publisher(Path, '/viz/ekf_estimate_path', path_qos)

        self.measurement_noise_std = 0.5
        self.process_noise_std = 0.3

        self.ekf = ExtendedKalmanFilter(self.process_noise_std, self.measurement_noise_std)

        self.true_path = Path()
        self.true_path.header.frame_id = 'map'
        self.noisy_path = Path()
        self.noisy_path.header.frame_id = 'map'
        self.ekf_path = Path()
        self.ekf_path.header.frame_id = 'map'

        # z is tracked separately with simple exponential smoothing since
        # the CTRV state only models 2D ground-plane motion (x, y, heading).
        self.z_estimate = None
        self.last_true_z = 0.0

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
        self.last_true_z = true_z

        noisy_x = true_x + np.random.normal(0, self.measurement_noise_std)
        noisy_y = true_y + np.random.normal(0, self.measurement_noise_std)
        noisy_z = true_z + np.random.normal(0, self.measurement_noise_std)

        if not self.ekf.initialized:
            self.ekf.initialize(noisy_x, noisy_y)
            self.z_estimate = noisy_z

        self.ekf.predict(dt)
        self.ekf.update(noisy_x, noisy_y)

        # Simple 1D low-pass filter for altitude (kept separate from CTRV state)
        alpha = 0.3
        self.z_estimate = alpha * noisy_z + (1 - alpha) * self.z_estimate

        ekf_x, ekf_y = self.ekf.position
        ekf_z = self.z_estimate

        if self.log_counter % 20 == 0:
            err_before = np.sqrt((noisy_x - true_x) ** 2 + (noisy_y - true_y) ** 2)
            err_after = np.sqrt((ekf_x - true_x) ** 2 + (ekf_y - true_y) ** 2)
            self.get_logger().info(
                f'Noisy error: {err_before:.3f}m | EKF error: {err_after:.3f}m'
            )
        self.log_counter += 1

        stamp = now.to_msg()
        self._append_and_publish(self.true_path, self.true_path_pub, true_x, true_y, true_z, stamp)
        self._append_and_publish(self.noisy_path, self.noisy_path_pub, noisy_x, noisy_y, noisy_z, stamp)
        self._append_and_publish(self.ekf_path, self.ekf_path_pub, ekf_x, ekf_y, ekf_z, stamp)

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
    node = EKFNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
