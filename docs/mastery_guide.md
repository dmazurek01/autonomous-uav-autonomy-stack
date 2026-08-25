# Autonomous UAV Autonomy Stack — Complete Project Mastery Guide

> **Update note**: Part 12 below describes an earlier, *reactive* live-replanning mission architecture. That design was later replaced by a one-shot, two-phase architecture (solve the whole mission once, then replay it) after the reactive design repeatedly hit the same livelock failure pattern at multiple independent trigger points. Part 12 is kept below as an accurate record of that real debugging process — see [`lessons_learned.md`](lessons_learned.md) and [`../03_multi_agent_capstone/README.md`](../03_multi_agent_capstone/README.md) for the current, working architecture and the full account of why it changed.


This document is written so you can study it, internalize it, and explain every piece of this project in your own words — to a professor, an interviewer, or an engineer you're networking with. It covers the full arc: from a blank WSL terminal to a multi-vehicle formation flight system with real aerodynamics, moving-threat avoidance, and a fuel-aware mission architecture.

---

## Part 1 — The Simulation Foundation

**What it is:** PX4 SITL (Software In The Loop) runs the *actual* flight-controller firmware — the same code that would run on real hardware — on a regular computer, talking to Gazebo (a physics simulator) instead of real motors and sensors. This is the standard way the drone industry develops and tests autonomy code before ever touching real hardware.

**The bridge to ROS 2:** PX4 doesn't speak ROS 2 natively — it runs an internal XRCE-DDS *client*. The **micro-XRCE-DDS-Agent** is the *server* half of that bridge, translating PX4's internal state into real ROS 2 topics (`/fmu/out/vehicle_local_position_v1`, etc.) and routing ROS 2 commands back into PX4 (`/fmu/in/trajectory_setpoint`, etc.).

**Key thing to be able to explain:** PX4 requires a continuous stream of `OffboardControlMode` + `TrajectorySetpoint` messages at ≥2Hz *before and during* Offboard mode, or it rejects/exits the mode — this is a real safety mechanism (loss of that stream looks like a lost link). PX4 also refuses to arm without at least one confirmed ground-control-station (QGroundControl) heartbeat — even for fully autonomous flights — another real safety interlock you had to work around, not a bug.

---

## Part 2 — Trajectory Generation: Quintic Minimum-Jerk

Moving between waypoints smoothly (not snapping) uses a **quintic (5th-order) polynomial** per segment. For normalized time `τ = t/T ∈ [0,1]`:

```
s(τ)  = 10τ³ − 15τ⁴ + 6τ⁵          (position blend)
ṡ(τ)  = 30τ² − 60τ³ + 30τ⁴         (velocity blend)
```

This specific polynomial is the classical Flash & Hogan (1985) minimum-jerk solution — constructed so velocity *and* acceleration are exactly zero at both ends of each segment, which is what produces the smooth ease-in/ease-out feel. You fed the velocity term through as **feedforward** alongside position, which reduces tracking lag because the controller has advance knowledge of where the setpoint is already heading, not just where it currently is.

---

## Part 3 — State Estimation: Kalman Filter and EKF

### Linear Kalman Filter (constant-velocity model)

State `x = [position, velocity]`. Every cycle:

**Predict:**
```
x̂⁻ = F·x̂          where F = [[1, dt], [0, 1]]
P⁻ = F·P·Fᵀ + Q
```

**Update** (on a new measurement `z`):
```
y = z − H·x̂⁻                  (innovation)
S = H·P⁻·Hᵀ + R                (innovation covariance)
K = P⁻·Hᵀ·S⁻¹                  (Kalman gain)
x̂ = x̂⁻ + K·y
P = (I − K·H)·P⁻
```

**The core intuition to be able to state out loud:** the Kalman gain `K` is a *trust ratio* between your model (`Q`, process noise — how much you distrust your own motion model) and your sensor (`R`, measurement noise — how much you distrust incoming data). You validated this by synthetically corrupting PX4's own EKF2 output with Gaussian noise, running your filter on it, and showing it tracked closer to ground truth than the raw noisy signal — direct, quantified proof it worked.

### Extended Kalman Filter (CTRV model)

Real motion (turning) is nonlinear. CTRV state `[x, y, v, θ, ω]` has a genuinely nonlinear process model:
```
x(t+dt) = x + (v/ω)[sin(θ+ω·dt) − sin(θ)]
y(t+dt) = y + (v/ω)[−cos(θ+ω·dt) + cos(θ)]
```
Since there's no single fixed matrix for this, an EKF **linearizes around the current estimate at every timestep** by computing the Jacobian of this nonlinear function and using *that* in place of a constant `F`.

**The genuinely valuable finding you made:** CTRV handled turns better than the linear KF (it explicitly models heading/turn-rate) but performed *worse* during hover, because as velocity `v → 0`, nearly every Jacobian term involving heading is scaled by `v` — position measurements stop constraining heading at all, and the estimate free-drifts. This is a real, known limitation of CTRV-style models (designed for cars, which are almost always moving), and diagnosing it yourself is a legitimately strong piece of applied estimation-theory reasoning.

---

## Part 4 — Control Theory: LQR

You replaced PX4's own position controller with a control law you derived: each axis modeled as a **double integrator**, state `[position, velocity]`, input `acceleration`:
```
A = [[0,1],[0,0]],  B = [[0],[1]]
```
LQR minimizes `J = ∫(xᵀQx + uᵀRu)dt`, solved via the **Continuous Algebraic Riccati Equation**:
```
AᵀP + PA − PBR⁻¹BᵀP + Q = 0
K = R⁻¹BᵀP
u = −K(x − x_ref)
```
You switched PX4's `OffboardControlMode` to `acceleration = True` and published your own computed acceleration — PX4's inner-loop attitude/rate controllers still did the actual motor mixing; you replaced the outer-loop *decision*, not the whole control stack. This is the correct, real architecture for outer-loop autonomy research.

---

## Part 5 — Path Planning: RRT\*, Dubins, and Kinodynamic Planning

**RRT\*** builds a tree of collision-free connections, and — the "star" — actively **rewires** as it grows: for every new node, it checks nearby existing nodes to find the cheapest valid connection, then checks whether routing *other* nearby nodes through the new node would now be cheaper. This is what makes it converge toward the shortest path, not just *a* path, given enough iterations.

**Dubins paths** are the provably shortest path between two poses (position + heading) for a vehicle with a fixed minimum turning radius moving at constant speed (Dubins, 1957) — the right abstraction for fixed-wing aircraft, which can't hover or turn in place. Every Dubins path decomposes into one of six arc/line combinations (`LSL`, `RSR`, `LSR`, `RSL`, `RLR`, `LRL`). You built this from scratch and validated it with a self-test before trusting it inside a planner — a real, disciplined engineering habit.

**Dubins-RRT\*** fused the two: every tree edge is measured by *real Dubins path length*, not Euclidean distance, so the tree genuinely respects the turning-radius constraint from the first candidate connection onward.

**Kinodynamic RRT** went further: real point-mass aircraft dynamics, state `[x,y,z,θ,v]`, with a discrete menu of control primitives (bank, climb, accel) forward-simulated via RK4. **Important honest distinction:** this is RRT with primitive sampling, *not* true RRT\* — exact rewiring needs a closed-form two-point boundary-value solution, which this dynamics model doesn't have (unlike Dubins). Being precise about this distinction is itself a sign of real understanding.

---

## Part 6 — Real Aerodynamics

You grounded the aircraft's limits in actual aerodynamic theory rather than arbitrary numbers:

**Reynolds number** (laminar vs. turbulent flow):
```
Re = ρ·v·L / μ
```

**Lift and drag**, and the **drag polar** (splitting parasitic from induced drag):
```
L = 0.5·ρ·v²·S·C_L
D = 0.5·ρ·v²·S·C_D
C_D = C_D0 + C_Di,   C_Di = C_L² / (π·e·AR)
```

**The genuinely important physical insight:** in a banked turn, lift must overcome weight *and* provide centripetal force: `L = W/cos(bank)`. This raises the required `C_L`, and if it exceeds `C_Lmax`, the aircraft **stalls** — a real phenomenon called *accelerated stall*. You derived the minimum safe speed at any bank angle directly from this and used it as a hard planner constraint — not an arbitrary speed floor, but one derived from the actual lift equation.

**A second key finding:** induced drag scales with `1/v⁴` (since `C_L ∝ 1/v²` and `C_Di ∝ C_L²`). At cruise speed, `C_Di` was only ~5% of total drag for your airframe; near stall speed, it rose to ~40-50%. This is *why* formation-flight energy savings only became measurable at lower speeds and longer distances — you derived and then experimentally confirmed a real aerodynamic relationship, not just tuned a number until it looked right.

---

## Part 7 — Time-Optimal Trajectory Optimization (Direct Collocation)

This is the technique that separates your project from the earlier RRT-based planners: instead of *searching* for a feasible path, it **formulates the entire flight as one nonlinear program** and asks a real solver (IPOPT, via CasADi) to find the values that minimize time while satisfying every constraint simultaneously.

**Direct collocation**: state and control variables at every discrete time node, connected by RK4-integrated dynamics constraints:
```
X[k+1] = X[k] + (dt/6)(k1 + 2k2 + 2k3 + k4)     — standard RK4
```
Total flight time `T` is itself a **free decision variable** — the solver picks it, not you. Minimizing `T` directly, with real bank/climb/stall/obstacle constraints, produced genuinely time-optimal behavior: the solver independently discovered it should accelerate to max speed and hold it — something none of your earlier search-based planners ever did, because none of them were actually optimizing anything, only finding *a* valid path.

**The debugging journey here is worth being able to narrate precisely**, because it's a real lesson in numerical optimization:
1. **Obstacle-clearance ruled out** as a cause of one persistent failure (measured 15-70m of real clearance).
2. **Wrong assumed heading** at a segment boundary — proved by comparing the *actual* solved arrival heading against what was assumed for the next segment.
3. **Dynamically-inconsistent initial guess** — a straight-line position guess paired with a separately-interpolated heading contradicts the real dynamics for large turns, which can trap a gradient-based solver in a bad region. Fixed by *forward-simulating* a physically consistent guess instead.
4. **Multi-start with automatic splitting** — since IPOPT is a *local* solver, one bad initial guess fails the same way every time. Trying several qualitatively different guesses (forcing the turn "the long way," varying speed targets) and automatically splitting a hard segment at a midpoint if all guesses fail gave the system genuine self-recovery instead of a hard stop.

**The critical, non-obvious distinction you learned to check:** `Maximum_Iterations_Exceeded` and `Infeasible_Problem_Detected` are *not* the same failure. The former usually means the solver has a near-converged, physically reasonable answer sitting in its last iterate — just not confirmed-optimal — and accepting that iterate (never for genuine infeasibility) is standard, legitimate practice, not cutting corners.

---

## Part 8 — Non-Blocking Dynamic Replanning

A naive replanning loop *blocks* the whole node for however long a solve takes (often tens of seconds) — nothing else can update, including the aircraft's simulated position. The fix: run solves on a **background thread**, with results handed back through a thread-safe queue and processed only on the main thread (which owns all ROS publishing). This is the honest, real architecture for "replan while still flying the current plan" — the same pattern real onboard flight computers use.

**A subtle bug worth remembering:** the very first solve (no prior plan) must be treated differently from a genuine replan when computing how much of a new plan's duration has already "elapsed" — conflating the two caused a plan to be marked 100% complete the instant it was accepted, because the solve time itself got mistaken for flight time.

---

## Part 9 — Multi-Vehicle Swarm Optimization

Extending the single-vehicle solver to N vehicles solved **simultaneously** required a key architectural decision: every vehicle shares **one common time grid** (same `T`, same node count), so node `k` means the same real instant for every aircraft — which is what makes pairwise separation constraints well-defined:
```
(xᵢ − xⱼ)² + (yᵢ − yⱼ)² + (zᵢ − zⱼ)² ≥ min_separation²,   for every shared node k
```

**A recurring, important bug class you diagnosed multiple times**: constraining separation at node `k=0` — each vehicle's *actual current position*, already fixed by reality — can make a problem literally impossible if two real aircraft happen to already be closer than the minimum at the instant a new solve begins. The fix is philosophical as much as technical: **separation should only govern the future the solver actually controls**, so the constraint loop must start at `k=1`, never `k=0`.

**Task assignment**: which aircraft goes to which mission was solved with the **Hungarian algorithm** (`scipy.optimize.linear_sum_assignment`) — a real, classical combinatorial-optimization tool, minimizing total estimated mission time across all pairings at once.

---

## Part 10 — Real Energy-Based Formation Flight

Your first attempt used an artificial "position bonus" rewarding a follower for sitting near a leader — and you correctly identified this was physically dishonest: nothing in the model connected position to any real cost, so the reward was fighting pure time-minimization for no physical reason.

**The honest fix:** compute genuine instantaneous power and integrate it into the objective.
```
Power_aero = Drag · v = 0.5·ρ·v³·S·C_D
Power_grav = m·g·ḣ                    (ḣ = rate of altitude gain)
E = Σ (Power_aero + Power_grav) · dt
minimize(w_time·T + w_energy·E)
```

**Formation flight's real physical benefit** — wingtip-vortex drafting — only ever reduces the **induced drag term**, never parasitic drag (that's a property of the airframe in undisturbed air, not affected by nearby aircraft):
```
C_Di,follower = C_Di · (1 − η_max · wake_proximity)
```
`wake_proximity` is a smooth Gaussian function of the follower's position relative to the leader's heading-aligned reference frame — deliberately made **wider than the literal physical sweet spot**, because a too-narrow Gaussian creates a vanishing-gradient problem: if two aircraft start further apart than the Gaussian's width, its value (and gradient) are numerically indistinguishable from zero everywhere reachable, giving the solver no usable signal to follow.

**Validated result, worth being able to quote precisely:** a full-mission A/B test (formation energy-awareness OFF vs. ON, same random seed) showed a **~31-36% reduction in total fleet energy consumption**, in one case with *no time penalty* — the energy-aware path was simply better overall on that mission profile, not a pure tradeoff.

---

## Part 11 — Moving Obstacle Avoidance

A thrown "rock" is real projectile motion:
```
x(t) = x₀ + vₓ·t
y(t) = y₀ + v_y·t
z(t) = z₀ + v_z·t + ½·g·t²
```

**The genuinely hard part:** since total flight time `T` is a free decision variable, node `k`'s real-world time isn't known ahead of time — it's `t_k = k·(T/N)`, which depends on a variable the solver is still solving for. The obstacle's position had to be expressed **symbolically in CasADi**, in terms of `T` itself, so the avoidance constraint stays correct no matter what duration the solver ultimately picks:
```
distance(vehicle[k], rock_position(k·T/N)) ≥ safe_radius,   for every node k
```
This combines a moving threat *and* a free final time simultaneously — a step beyond most introductory treatments of moving-obstacle avoidance, which usually assume a fixed total time. Validated with a direct test: total mission time increased when a threat was added (proving the constraint was actively shaping the path), and closest approach landed right at the required boundary (2.61m against a 2.50m minimum) — the same "hugs the constraint exactly" signature that proved every hard constraint in this project actually worked.

---

## Part 12 — Mission Architecture: Consolidation, Fuel, Phases, Search

**The consolidation lesson** (a real software-engineering lesson, not just a robotics one): three separate files independently duplicating the same mission logic meant fixes landed in one copy but not the others, producing confusing, seemingly-random regressions. The fix was architectural: **one authoritative `MissionSim` class**, imported by both the ROS visualization node and the headless validation script — a single source of truth.

**Fuel budget**: each aircraft carries a finite energy budget in joules, genuinely decremented using the same energy-accounting method as the fleet-energy tracking. Once any formation aircraft's remaining fuel drops to a reserve fraction, the *entire mission* transitions to EGRESS — a real resource constraint driving real decisions (an aircraft too low on fuel won't be assigned a new intercept).

**Mission phases** (`INGRESS → SEARCH → EGRESS`) replaced a vague, ad-hoc "far corridor point" recomputed differently every replan with a **persistent, well-defined goal** at every point in the mission — the formation's target is always exactly one of: the search area entry point, the current lawnmower sweep waypoint, or the fixed home base.

**Active search pattern**: a real lawnmower sweep (`generate_search_pattern`) over a defined rectangular area — genuine active coverage instead of a straight line hoping to pass near hidden targets.

**A critical, subtle bug and its fix, worth being able to narrate precisely:** a failed replan attempt (common with hard multi-aircraft transitions) could leave an aircraft's *mode* changed (e.g., to `SOLO`) even though no valid trajectory backed that mode — meaning it kept flying an old, unrelated plan while "believing" it was doing something else, producing exactly the aimless "wandering" behavior you noticed. The fix: every state change within a simulation tick (mode flips, phase transitions, detection flags) is applied **tentatively**, collected as a list of rollback closures, and if the resulting replan fails, every change from that tick is fully undone before the next tick retries — a real "transactional state update" pattern, borrowed conceptually from how database transactions guarantee consistency.

---

## Part 13 — Validation: Monte Carlo and A/B Testing

Running the full mission dozens of times with different random threat placements (`Monte Carlo`) and reporting hard statistics — success rate, mission-time distribution, and critically, the **minimum separation ever observed across every run** — turns "it worked once" into "it's been tested." Finding minimum separation consistently *above* the required threshold across many runs is direct, quantified proof the safety constraint held with real margin, not just barely.

---

## The Honest, Recurring Meta-Lesson

Across every phase of this project, the same debugging pattern kept proving correct: **when something breaks, get real evidence before changing anything** — isolate the failing case standalone, print the solver's actual last-attempted values, distinguish between genuinely different failure types (`Infeasible` vs. `Maximum_Iterations_Exceeded`), and verify a fix actually landed in the file (and the *built* copy, not just the source) before declaring it fixed. Several real bugs in this project were caused by exactly that last thing — an edit that looked correct but silently failed to save, or a stale build artifact. That discipline — verify before you trust, and get evidence before you theorize — is itself one of the most transferable skills this project built, independent of any specific algorithm.
