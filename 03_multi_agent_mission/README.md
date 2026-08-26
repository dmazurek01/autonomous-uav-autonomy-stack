# Track 3 — Multi-Agent Mission

Three fixed-wing aircraft — one lead and two "hunters" — launch together in formation, fly a short joint leg with an energy-saving objective active, then split off to their own individual targets. The whole mission is solved once, before any simulation or visualization starts.

## What's in here

`mission.py`, `swarm_optimizer.py`, and `moving_obstacles.py` are plain Python + CasADi - no ROS needed. Everything is bundled into one real, installable package: `multi_agent_mission/`.

| File / Node | Purpose | Needs ROS 2? |
|---|---|---|
| `swarm_optimizer.py` | Two multi-vehicle solver variants (shared time grid, and independent time per vehicle) using direct collocation via CasADi/IPOPT | No |
| `moving_obstacles.py` | A time-varying obstacle representation for a free-final-time optimization | No |
| `mission.py` | The two-phase mission logic — the formation leg, the diverging leg, and stitching them together | No |
| `ros2_visualization_node` | Plays back the solved mission in RViz | Yes |
| `tests/test_mission_mocked.py` | Fast tests of the mission logic against a fake solver, so I can check the logic without waiting on a real optimization | No |

## Try the mission logic with zero setup

```bash
pip install casadi
cd multi_agent_mission
python3 tests/test_mission_mocked.py
```

Or run this alongside the other tracks' standalone pieces at once from the repo root: `python3 quickstart.py`.

## Running the ROS 2 demo

This doesn't connect to a live vehicle, so it only needs **ROS 2 (Jazzy)** - no PX4 or Gazebo. It does depend on the `fixed_wing_autonomy` package from Track 2 (for `AircraftParameters`), so build both in the same workspace:

```bash
cd ~/your_ros2_workspace/src
cp -r ../autonomous-uav-autonomy-stack/02_fixed_wing_autonomy/fixed_wing_autonomy .
cp -r multi_agent_mission .
cd ~/your_ros2_workspace
colcon build --packages-select fixed_wing_autonomy multi_agent_mission
source install/setup.bash
ros2 launch multi_agent_mission mission_demo.launch.py
```

The console logs Phase A solving, then a small isolated energy comparison, then Phase B — expect somewhere around 20-40 seconds total.

## Why this replaced an earlier, reactive design

I originally built this as a live simulation — a mission loop that detected events (a target found, a threat spotted) and triggered a fresh solve mid-flight in response. That approach kept hitting the same failure pattern in different places: a failed solve would roll back a decision, but the aircraft's actual position never changed, so the exact same doomed solve would get attempted again on the very next tick. I found and patched this four separate times at four different trigger points before I realized the live-replanning design itself was the problem, not any one bug.

The fix was to stop making decisions live — solve the whole mission once, up front, then just play back the result. If nothing gets decided during simulation, that whole class of bug can't happen. The full account of getting there is in [`../docs/lessons_learned.md`](../docs/lessons_learned.md).

## Known limitations

- `solve_swarm_independent_time` doesn't enforce real-time separation between vehicles, since once each vehicle has its own flight duration, "at the same instant" stops being well-defined across them. This works for this mission specifically because the vehicles only share space briefly at launch (which I exclude from the distance check) before heading to different areas — it wouldn't be safe to assume in a mission where paths could cross again later.
- The formation-energy model isn't active in the main three-vehicle solve — combining it with the joint solve caused solves to fail for reasons I didn't fully track down given the time I had. Instead, I validate the same real physics in a smaller, separate two-vehicle calculation and report it alongside the main mission.
- The loiter behavior after a vehicle finishes its own leg early is a smoothed visual approximation, not a fully re-optimized rendezvous with the other aircraft.
