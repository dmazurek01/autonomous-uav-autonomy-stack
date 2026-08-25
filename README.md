# Autonomous UAV Autonomy Stack

This is a project I built over a summer, covering simulation, state estimation, control theory, motion planning, nonlinear trajectory optimization, and multi-agent coordination for autonomous flight. I worked with both a quadrotor and a fixed-wing aircraft in PX4 SITL, Gazebo, and ROS 2, alongside my autonomous-flight research at Purdue's PURT facility.

I wanted this to go past "wire together some existing libraries." Every algorithm here I implemented myself and tested against real physics (aerodynamics, stall limits, minimum turning radius) and real solver behavior (infeasibility, initial-guess sensitivity, when a nonlinear optimizer needs a smarter starting point to converge).

## Why three tracks

A quadrotor and a fixed-wing aircraft fly very differently — a quadrotor can hover and move in any direction, while a fixed-wing aircraft can't hover, has to stay above a minimum airspeed, and can only turn as tightly as its physics allow. I split the repo around that distinction:

| Track | Vehicle | What's inside |
|---|---|---|
| [`01_quadrotor_autonomy/`](01_quadrotor_autonomy/) | Quadrotor | Offboard control, minimum-jerk trajectories, Kalman filtering (linear + Extended), LQR control, RRT\* path planning |
| [`02_fixed_wing_autonomy/`](02_fixed_wing_autonomy/) | Fixed-wing | Dubins paths, kinodynamic planning with real aerodynamics, nonlinear time-optimal trajectory optimization (CasADi/IPOPT) |
| [`03_multi_agent_mission/`](03_multi_agent_mission/) | 3-vehicle fixed-wing fleet | Joint multi-vehicle trajectory optimization, formation-flight energy savings, a one-shot mission planning setup |

## The common thread

Most of what I built here runs on **direct collocation trajectory optimization** — instead of searching for a path, I set up the entire flight as one nonlinear program (state and control at every timestep, tied together with RK4-integrated dynamics) and hand it to IPOPT to solve for the actual time- or energy-optimal answer, subject to real constraints. This is the same category of technique used in real aerospace trajectory design, just at a much smaller scale.

## What I'm most proud of

- Watching the solver independently discover that accelerating to max speed and holding it minimizes flight time — I never told it to do that, it just fell out of the math.
- Building a formation-flight energy model from actual drag-polar aerodynamics (not a made-up reward function) and seeing it produce a real 25–39% reduction in fleet energy consumption.
- Getting three aircraft to solve a joint trajectory together — flying in formation, then splitting off to individual targets — with real collision-avoidance constraints holding the whole time.

## Known limitations

- An earlier version of the multi-agent mission used a live, reactive replanning setup that kept hitting the same failure pattern at different points in the code before I redesigned it into the current one-shot approach — the full story is in [`docs/lessons_learned.md`](docs/lessons_learned.md).
- The loiter behavior after a sub-mission finishes is a smoothed visual approximation, not a fully re-optimized rendezvous.

## Getting started

Each track has its own README with setup and run instructions. Everything targets **ROS 2 (Jazzy)**, **PX4 SITL**, **Gazebo**, and **CasADi + IPOPT** for the optimization pieces.

```bash
pip install casadi
```

## About this project

I'm an undergraduate studying Aerospace Engineering at Purdue. This project ran alongside my research at PURT on trajectory optimization and autonomous flight for fixed-wing aircraft. The full technical write-up — equations, design decisions, and what I learned along the way — is in [`docs/mastery_guide.md`](docs/mastery_guide.md).
