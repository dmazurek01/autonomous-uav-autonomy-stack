# Track 2 — Fixed-Wing Autonomy

A fixed-wing aircraft can't hover, has to stay above a minimum airspeed, and can only turn as tightly as its physics allow. That's a genuinely different planning problem from the quadrotor in Track 1, so I approached it with different tools.

## What's in here

`dubins_path.py`, `aircraft_dynamics.py`, and `trajectory_optimizer.py` are plain Python + CasADi - no ROS needed to run or read them, and each has a runnable self-test at the bottom. The rest are ROS 2 nodes, all bundled into one real, installable package: `fixed_wing_autonomy/`.

| File / Node | What I built | Needs ROS 2? |
|---|---|---|
| `dubins_path.py` | The provably shortest path between two poses for a constant-turning-radius vehicle (Dubins, 1957) — all 6 path types | No |
| `dubins_rrt_star_node` | Dubins-RRT\*: every nearest-neighbor, steering, and rewiring decision uses the exact Dubins path length, not a Euclidean shortcut | Yes |
| `aircraft_dynamics.py` | Point-mass fixed-wing dynamics built on real aerodynamics — Reynolds number, drag polar, accelerated-stall speed | No |
| `kinodynamic_rrt_node` | RRT with control-primitive sampling over the full aircraft state (position, heading, and speed together) | Yes |
| `trajectory_optimizer.py` | Direct-collocation time-optimal trajectory optimization using CasADi + IPOPT — this is the core result of this track | No |
| `trajectory_opt_node` | A multi-gate mission using the optimizer, with a speed-colored path in RViz | Yes |

## Try the algorithms with zero setup

```bash
pip install casadi
cd fixed_wing_autonomy/fixed_wing_autonomy
python3 dubins_path.py
python3 trajectory_optimizer.py
```

Or run all of these plus the other tracks' standalone pieces at once from the repo root: `python3 quickstart.py`.

## Running the ROS 2 demo

None of the nodes in this track connect to a live vehicle, so this only needs **ROS 2 (Jazzy)** - no PX4 or Gazebo required:

```bash
cd ~/your_ros2_workspace/src
cp -r fixed_wing_autonomy .
cd ~/your_ros2_workspace
colcon build --packages-select fixed_wing_autonomy
source install/setup.bash
ros2 launch fixed_wing_autonomy trajectory_opt_demo.launch.py
```

That launch file brings up RViz already configured, alongside the trajectory optimizer node — the flagship result of this track, with a speed-colored path threading through all four gates.

## A distinction I try to be precise about

**Dubins-RRT\* is real RRT\*** — there's a closed-form exact solution for connecting any two poses, so true optimal rewiring works. **Kinodynamic RRT is not RRT\*** — true optimal rewiring needs solving a two-point boundary value problem that doesn't have a closed form for this richer dynamics model (variable speed, bank, and climb all together). This is a standard tradeoff in motion planning, and I'd rather state it clearly than imply the kinodynamic planner does something it doesn't.

## The trajectory optimizer: how I actually got it working

The module docstring in `trajectory_optimizer.py` walks through a debugging process I went through: a multi-gate course kept failing on one specific segment that needed a big heading change combined with a climb. I ruled out a few things first — obstacles (checked, plenty of clearance), an assumed heading at the previous gate (checked, the solver's real arrival heading was way off from what I'd guessed), and just splitting the waypoint in half (didn't actually make the turn any easier).

What was actually going on: my initial guess for the solver interpolated position in a straight line, but interpolated heading separately — which is a fine approximation for a small turn, but badly inconsistent with the real dynamics for a large one, since position and heading are linked (`ẋ = v·cos(θ)`). Once I fixed the guess to forward-simulate a single physically consistent path instead, the exact course that used to fail solved cleanly, every time, with zero automatic splits needed.
