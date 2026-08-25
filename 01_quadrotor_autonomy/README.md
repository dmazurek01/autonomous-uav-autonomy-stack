# Track 1 — Quadrotor Autonomy

I started with the quadrotor because it's holonomic — it can hover and move in any direction — which made it a simpler place to focus on state estimation and control theory before dealing with the extra kinematic constraints of a fixed-wing aircraft (that's Track 2).

## What's in here

| File | What I built |
|---|---|
| `offboard_control_node.py` | PX4 offboard control with quintic (minimum-jerk) trajectory following, including velocity feedforward |
| `waypoint_publisher_node.py` | Mission waypoint definitions plus RViz markers |
| `kalman_filter_node.py` | A linear (constant-velocity) Kalman Filter, tested against synthetically noised ground truth |
| `ekf_node.py` | An Extended Kalman Filter using the CTRV (Constant Turn Rate and Velocity) motion model |
| `lqr_controller_node.py` | An LQR outer-loop position controller, replacing PX4's own position control with a control law I derived myself |
| `rrt_star_planner_node.py` | 3D RRT\* motion planning with sphere/box obstacles and required pass-through "gates" |

## Setup

You'll need PX4 SITL, Gazebo, and ROS 2 (Jazzy) with `px4_msgs` built. Each file here is a ROS 2 node — drop it into an `ament_python` package (something like `ros2 pkg create <name> --build-type ament_python --dependencies rclpy px4_msgs std_msgs nav_msgs geometry_msgs visualization_msgs`), register its `main` function in `setup.py`, then:

```bash
colcon build --packages-select <package_name>
source install/setup.bash
ros2 run <package_name> <node_name>
```

## A finding I didn't expect

When I compared the EKF against my simpler linear Kalman Filter, I found something worth mentioning: CTRV tracks turns better since it explicitly models heading and turn rate, but it actually performs worse than the plain linear filter near hover. As velocity gets close to zero, nearly every term in the CTRV Jacobian that involves heading gets scaled by velocity, so position measurements basically stop constraining heading at all and the heading estimate can drift on its own. This turns out to be a known limitation of CTRV-style models, which are built for things that are almost always moving, like cars — not something wrong with my implementation, just a real tradeoff in choosing that model.

## A note on the LQR controller

"Replacing PX4's controller" can mean two very different things. Fully replacing it — computing raw motor thrust and skipping PX4's attitude/rate controllers — means modeling complete 6-DOF rigid-body dynamics and motor mixing, which is its own multi-week project. What I actually built is an outer-loop replacement: I compute the position/velocity control decision myself, and PX4's inner-loop attitude/rate controllers still handle the physical actuation. This is the standard way outer-loop autonomy work is actually done — PX4's offboard mode with acceleration setpoints exists specifically for this.
