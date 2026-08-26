# Track 1 — Quadrotor Autonomy

I started with the quadrotor because it's holonomic — it can hover and move in any direction — which made it a simpler place to focus on state estimation and control theory before dealing with the extra kinematic constraints of a fixed-wing aircraft (that's Track 2).

## What's in here

This is a real, installable ROS 2 (`ament_python`) package: `quadrotor_autonomy/`.

| Node | What I built |
|---|---|
| `offboard_control_node` | PX4 offboard control with quintic (minimum-jerk) trajectory following, including velocity feedforward |
| `waypoint_publisher_node` | Mission waypoint definitions plus RViz markers |
| `kalman_filter_node` | A linear (constant-velocity) Kalman Filter, tested against synthetically noised ground truth |
| `ekf_node` | An Extended Kalman Filter using the CTRV (Constant Turn Rate and Velocity) motion model |
| `lqr_controller_node` | An LQR outer-loop position controller, replacing PX4's own position control with a control law I derived myself |
| `rrt_star_planner_node` | 3D RRT\* motion planning with sphere/box obstacles and required pass-through "gates" |

## Setup

This is the one track that needs the full stack: **PX4 SITL, Gazebo, and ROS 2 (Jazzy)** with `px4_msgs` built (since these nodes connect to a live simulated vehicle). If you don't have this set up yet, [PX4's ROS 2 guide](https://docs.px4.io/main/en/ros2/user_guide.html) walks through it.

```bash
cd ~/your_ros2_workspace/src
cp -r quadrotor_autonomy .
cd ~/your_ros2_workspace
colcon build --packages-select quadrotor_autonomy
source install/setup.bash
```

## Running it

The most complete visual demo (RRT\* with gates) has a one-command launch that brings up RViz already configured:

```bash
ros2 launch quadrotor_autonomy quadrotor_demo.launch.py
```

For any other node individually:

```bash
ros2 run quadrotor_autonomy <node_name>
```

## A finding I didn't expect

When I compared the EKF against my simpler linear Kalman Filter, I found something worth mentioning: CTRV tracks turns better since it explicitly models heading and turn rate, but it actually performs worse than the plain linear filter near hover. As velocity gets close to zero, nearly every term in the CTRV Jacobian that involves heading gets scaled by velocity, so position measurements basically stop constraining heading at all and the heading estimate can drift on its own. This turns out to be a known limitation of CTRV-style models, which are built for things that are almost always moving, like cars — not something wrong with my implementation, just a real tradeoff in choosing that model.

## A note on the LQR controller

"Replacing PX4's controller" can mean two very different things. Fully replacing it — computing raw motor thrust and skipping PX4's attitude/rate controllers — means modeling complete 6-DOF rigid-body dynamics and motor mixing, which is its own multi-week project. What I actually built is an outer-loop replacement: I compute the position/velocity control decision myself, and PX4's inner-loop attitude/rate controllers still handle the physical actuation. This is the standard way outer-loop autonomy work is actually done — PX4's offboard mode with acceleration setpoints exists specifically for this.
