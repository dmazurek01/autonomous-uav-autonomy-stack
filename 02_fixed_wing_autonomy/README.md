# Track 2 — Fixed-Wing Autonomy

A fixed-wing aircraft cannot hover, must maintain a minimum airspeed, and has a hard minimum turning radius — genuinely different constraints from the quadrotor in Track 1, requiring different planning and control approaches entirely.

## Files, in the order this track was actually built

| File | Demonstrates | Requires ROS 2? |
|---|---|---|
| `dubins_path.py` | Provably shortest path between two poses for a constant-turning-radius vehicle (Dubins, 1957) — all 6 path primitives | No |
| `dubins_rrt_star_node.py` | Dubins-RRT\*: every nearest-neighbor/steering/rewiring decision uses the exact Dubins path length, not a Euclidean approximation | Yes |
| `aircraft_dynamics.py` | Point-mass fixed-wing dynamics grounded in real aerodynamics (Reynolds number, drag polar, accelerated-stall speed) | No |
| `kinodynamic_rrt_node.py` | RRT with control-primitive sampling over the full aircraft state (position, heading, AND speed together) | Yes |
| `trajectory_optimizer.py` | Direct-collocation time-optimal trajectory optimization (CasADi + IPOPT) — the core algorithmic result of this track | No |
| `trajectory_opt_node.py` | Multi-gate mission using the optimizer, with speed-colored path visualization | Yes |

Every non-ROS file above can be run and verified standalone — `dubins_path.py` and `trajectory_optimizer.py` both include real, runnable self-tests at the bottom (`python3 dubins_path.py` / `python3 trajectory_optimizer.py`).

## An important, honest distinction

**Dubins-RRT\* is genuinely RRT\*** — it has a closed-form exact solution for connecting any two poses, so true optimal rewiring is possible. **Kinodynamic RRT is NOT RRT\*** — true optimal rewiring requires solving a two-point boundary value problem that has no closed form for this richer dynamics model (variable speed, bank, and climb together). This is a real, standard tradeoff in motion planning research, and stating it precisely is more accurate — and more impressive — than overclaiming.

## The trajectory optimizer: a debugging story worth reading

`trajectory_optimizer.py`'s module docstring documents a real, multi-step debugging process: a multi-gate course repeatedly failed on one specific segment requiring a large heading change combined with an altitude climb. Ruled out with real evidence before the actual cause was found:
- Obstacles (measured 15-70m of real clearance)
- An assumed intermediate-gate heading (proven wrong by directly comparing the solver's actual arrival heading against what was assumed)
- Naive waypoint splitting (didn't reduce the real difficulty)

**The actual cause**: the initial guess used straight-line position interpolation paired with a *separately* interpolated heading — physically inconsistent for any large turn, since position and heading are linked by the real dynamics (`ẋ = v·cos(θ)`). The fix (`_simulate_guess`) forward-simulates one physically-consistent guess instead. Verified: the exact 4-segment course that once failed now solves completely, with **zero automatic splits needed on any segment**.

## Setup

```bash
pip install casadi
```
For the ROS-dependent files, same PX4 SITL / ROS 2 (Jazzy) setup as Track 1.
