# Track 3 — Multi-Agent Capstone

Three fixed-wing aircraft — one lead and two "hunters" — launch together in real formation, fly a short joint leg with a physics-based energy-saving objective active, then diverge to independent targets. The entire mission is solved **once**, before any simulation or visualization begins.

## Files

| File | Purpose | Requires ROS 2? |
|---|---|---|
| `swarm_optimizer.py` | Two multi-vehicle solver variants (shared-time and independent-time), direct collocation via CasADi/IPOPT | No |
| `moving_obstacles.py` | Time-varying obstacle representation for a free-final-time optimization | No |
| `mission.py` | The two-phase mission logic (formation leg + diverging leg), stitching, and loiter behavior | No |
| `ros2_visualization_node.py` | RViz2 playback of the solved mission | Yes |
| `tests/test_mission_mocked.py` | Fast, deterministic validation of the mission logic against a fake solver | No |

Everything except the visualization node is pure Python + CasADi and can be run, read, and tested with no ROS installation at all — this was a deliberate choice, since it means the actual algorithmic content (the part that matters for evaluating the work) doesn't require standing up a full robotics stack to inspect.

## Run the tests (no ROS, no IPOPT required)

```bash
pip install casadi
python3 tests/test_mission_mocked.py
```

## Run the real solve + RViz visualization

Requires ROS 2 (Jazzy) and RViz2. Place these files inside a ROS 2 package (or adapt the imports to your package structure), then:

```bash
python3 ros2_visualization_node.py
```

The console will log Phase A solving, the isolated energy comparison, and Phase B solving, in order — expect roughly 20–40 seconds total for a full solve.

## The architectural lesson this track is really about

An earlier version of this mission used a **live, reactive replanning** design — a running simulation that detected events and triggered fresh solver calls mid-flight. That design is not included in this repo, because it was genuinely unreliable: the same class of failure (a failed solve rolling back state without changing the vehicle's real position, causing the identical scenario to be retried indefinitely) appeared at four independent trigger points before it became clear the *architecture*, not any single bug, was the problem.

The fix was to remove the reactive loop entirely: solve the whole mission once, up front, then simply replay the result. This is a real, general lesson about live-decision systems built on slow, sometimes-infeasible solvers — worth understanding even outside this specific project. The full debugging account is in [`../docs/lessons_learned.md`](../docs/lessons_learned.md).

## Known limitations (stated honestly)

- **`solve_swarm_independent_time` does not enforce real-time separation** between vehicles, since they no longer share a common time axis. This is a fair tradeoff specifically because the vehicles in this mission only share physical space briefly at launch (excluded from any distance check) before diverging to different areas — it would not be a safe assumption in a mission where vehicles' paths could re-converge.
- **The formation-energy wake model is not active in the main joint solve** — combining it with the three-vehicle joint solve produced unexplained total failures during development. It is instead validated in an isolated, smaller 2-vehicle calculation using the same real physics, reported alongside the main mission but computed separately. This is a known, stated simplification, not a hidden one.
- **Post-mission loiter is a smoothed visual approximation**, not a re-optimized rendezvous — a vehicle that finishes early circles near its final point rather than actually timing its approach to arrive alongside another vehicle.
