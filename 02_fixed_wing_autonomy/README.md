# Track 2 — Fixed-Wing Autonomy

A fixed-wing aircraft can't hover, has to stay above a minimum airspeed, and can only turn as tightly as its physics allow. That's a genuinely different planning problem from the quadrotor in Track 1, so I approached it with different tools.

## What's in here, in the order I actually built it

| File | What I built | Needs ROS 2? |
|---|---|---|
| `dubins_path.py` | The provably shortest path between two poses for a constant-turning-radius vehicle (Dubins, 1957) — all 6 path types | No |
| `dubins_rrt_star_node.py` | Dubins-RRT\*: every nearest-neighbor, steering, and rewiring decision uses the exact Dubins path length, not a Euclidean shortcut | Yes |
| `aircraft_dynamics.py` | Point-mass fixed-wing dynamics built on real aerodynamics — Reynolds number, drag polar, accelerated-stall speed | No |
| `kinodynamic_rrt_node.py` | RRT with control-primitive sampling over the full aircraft state (position, heading, and speed together) | Yes |
| `trajectory_optimizer.py` | Direct-collocation time-optimal trajectory optimization using CasADi + IPOPT — this is the core result of this track | No |
| `trajectory_opt_node.py` | A multi-gate mission using the optimizer, with a speed-colored path in RViz | Yes |

Everything that doesn't need ROS can be run and checked on its own — `dubins_path.py` and `trajectory_optimizer.py` both have self-tests you can run directly (`python3 dubins_path.py` / `python3 trajectory_optimizer.py`).

## A distinction I try to be precise about

**Dubins-RRT\* is real RRT\*** — there's a closed-form exact solution for connecting any two poses, so true optimal rewiring works. **Kinodynamic RRT is not RRT\*** — true optimal rewiring needs solving a two-point boundary value problem that doesn't have a closed form for this richer dynamics model (variable speed, bank, and climb all together). This is a standard tradeoff in motion planning, and I'd rather state it clearly than imply the kinodynamic planner does something it doesn't.

## The trajectory optimizer: how I actually got it working

The module docstring in `trajectory_optimizer.py` walks through a debugging process I went through: a multi-gate course kept failing on one specific segment that needed a big heading change combined with a climb. I ruled out a few things first — obstacles (checked, plenty of clearance), an assumed heading at the previous gate (checked, the solver's real arrival heading was way off from what I'd guessed), and just splitting the waypoint in half (didn't actually make the turn any easier).

What was actually going on: my initial guess for the solver interpolated position in a straight line, but interpolated heading separately — which is a fine approximation for a small turn, but badly inconsistent with the real dynamics for a large one, since position and heading are linked (`ẋ = v·cos(θ)`). Once I fixed the guess to forward-simulate a single physically consistent path instead, the exact course that used to fail solved cleanly, every time, with zero automatic splits needed.

## Setup

```bash
pip install casadi
```
For the ROS-dependent files, same PX4 SITL / ROS 2 (Jazzy) setup as Track 1.
