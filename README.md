# Autonomous UAV Autonomy Stack

A from-scratch autonomy stack spanning simulation, state estimation, control theory, motion planning, nonlinear trajectory optimization, and multi-agent coordination — built and validated in PX4 SITL / Gazebo / ROS 2, applied to both a quadrotor and a fixed-wing aircraft, and culminating in a multi-vehicle mission with real formation-flight energy savings.

This isn't a tutorial project. Every algorithm here was implemented, debugged, and empirically validated against real physics (aerodynamics, stall constraints, turning-radius limits) and real numerical optimization behavior (solver infeasibility, initial-guess sensitivity, multi-start recovery) — not just wired together from library calls.

## Why three tracks

A quadrotor and a fixed-wing aircraft have genuinely different kinematic constraints — a quadrotor can hover and move in any direction; a fixed-wing aircraft cannot hover, must maintain minimum airspeed, and has a hard minimum turning radius. This repo is organized around that real distinction:

| Track | Vehicle | What it demonstrates |
|---|---|---|
| [`01_quadrotor_autonomy/`](01_quadrotor_autonomy/) | Quadrotor (holonomic) | Offboard control, minimum-jerk trajectories, Kalman filtering (linear + Extended), LQR control, RRT\* path planning |
| [`02_fixed_wing_autonomy/`](02_fixed_wing_autonomy/) | Fixed-wing (Dubins-constrained) | Dubins paths, kinodynamic planning with real aerodynamics, nonlinear time-optimal trajectory optimization (CasADi/IPOPT), non-blocking dynamic replanning |
| [`03_multi_agent_capstone/`](03_multi_agent_capstone/) | 3-vehicle fixed-wing fleet | Joint multi-vehicle trajectory optimization, real physics-based formation-flight energy savings, one-shot mission planning architecture |

## The technical throughline

Every module in this repo is built on **direct collocation trajectory optimization** — formulating an entire flight as one nonlinear program (state and control at every discrete time step, connected by RK4-integrated dynamics) and handing it to a real nonlinear solver (IPOPT via CasADi) to find the genuinely time- and energy-optimal answer, subject to real aerodynamic and safety constraints. This is the same class of technique used in real aerospace trajectory optimization, not a simplified academic approximation.

## Key results

- **Real-time-optimal trajectories**: the solver independently discovers that accelerating to maximum speed minimizes flight time — a genuine emergent result, not a scripted behavior.
- **Formation-flight energy savings**: a physics-derived model of wingtip-vortex-induced drag reduction, validated to save **25–39% of fleet energy** in formation flight, computed directly from real drag-polar aerodynamics (not an arbitrary reward).
- **Multi-vehicle joint optimization**: three aircraft solved simultaneously — flying together in formation, then diverging to individual targets — with hard collision-avoidance constraints enforced throughout.

## What's honestly still a limitation

This project also documents real engineering failures and their fixes, because that's a more accurate and more valuable record than a project that "just worked":
- An earlier reactive, live-replanning multi-agent architecture repeatedly hit a livelock failure mode across multiple trigger points before being redesigned into the current one-shot architecture — see [`docs/lessons_learned.md`](docs/lessons_learned.md) for the full debugging account.
- Rendezvous/loiter behavior after a sub-mission completes is a smoothed visual approximation, not a fully re-optimized synchronized intercept.

## Getting started

See each track's own README for setup and run instructions. All code targets **ROS 2 (Jazzy)**, **PX4 SITL**, **Gazebo**, and **CasADi + IPOPT** for the optimization-based modules.

```bash
pip install casadi --break-system-packages
```

## Author's note

This project was built over a summer as an aerospace engineering undergraduate, alongside autonomous-flight research at Purdue's PURT facility. The full technical narrative — including the equations, the debugging process, and the reasoning behind every architectural decision — is documented in [`docs/mastery_guide.md`](docs/mastery_guide.md).
