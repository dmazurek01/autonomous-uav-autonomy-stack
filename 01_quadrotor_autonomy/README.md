# Track 1 — Quadrotor Autonomy

A quadrotor is holonomic — it can hover and move in any direction — which makes it the right starting point for state estimation and control theory before adding the harder kinematic constraints of a fixed-wing aircraft (see Track 2).

## Files

| File | Demonstrates |
|---|---|
| `offboard_control_node.py` | PX4 offboard control, quintic (minimum-jerk) trajectory following with velocity feedforward |
| `waypoint_publisher_node.py` | Mission waypoint definition + RViz markers |
| `kalman_filter_node.py` | Linear (constant-velocity) Kalman Filter, validated against synthetically-noised ground truth |
| `ekf_node.py` | Extended Kalman Filter with the CTRV (Constant Turn Rate and Velocity) nonlinear motion model |
| `lqr_controller_node.py` | LQR outer-loop position control, replacing PX4's own position controller with a derived control law |
| `rrt_star_planner_node.py` | 3D RRT* motion planning with sphere/box obstacles and required pass-through "gates" |

## Setup

Requires PX4 SITL, Gazebo, and ROS 2 (Jazzy) with `px4_msgs` built. Each file above is a ROS 2 node — place it inside an `ament_python` package (e.g. `ros2 pkg create <name> --build-type ament_python --dependencies rclpy px4_msgs std_msgs nav_msgs geometry_msgs visualization_msgs`), register its `main` function as a console script entry point in `setup.py`, then:

```bash
colcon build --packages-select <package_name>
source install/setup.bash
ros2 run <package_name> <node_name>
```

## A real, honest finding worth highlighting

Validating the EKF against the simpler linear Kalman Filter surfaced a genuine, documented limitation: **CTRV tracks turns better, but performs *worse* than the simple linear filter near hover.** As velocity approaches zero, nearly every term in the CTRV Jacobian involving heading is scaled by velocity — position measurements stop constraining heading at all, and the heading estimate can drift freely. This is a known, real property of CTRV-style models (designed for vehicles that are almost always moving, like cars), not a bug in this implementation — and diagnosing it is a legitimate piece of applied estimation-theory reasoning, not just "the filter worked."

## Architecture note: outer-loop vs. full replacement

"Replacing PX4's controller" has two very different meanings. Full replacement (computing raw motor thrust, bypassing PX4's attitude/rate controllers entirely) requires modeling complete 6-DOF rigid-body dynamics and motor mixing — a multi-week project even for professionals. `lqr_controller_node.py` implements the **outer-loop** replacement instead: it computes the actual position/velocity control decision, while PX4's own inner-loop attitude/rate controllers still handle physical actuation. This is the standard, real architecture used in actual drone research — PX4's offboard mode with acceleration setpoints exists specifically to support it.
