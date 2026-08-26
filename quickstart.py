#!/usr/bin/env python3
"""One-command demo of every core algorithm in this repo that doesn't
need ROS 2, PX4, or Gazebo - just Python and CasADi.

    pip install casadi
    python3 quickstart.py

This runs, in order:
  1. Dubins path math (Track 2) - shortest path between two poses
  2. Aircraft aerodynamics (Track 2) - real drag polar / stall speed numbers
  3. Time-optimal trajectory optimization (Track 2) - the flagship result,
     including the exact 4-gate course that once needed real debugging
  4. Multi-agent mission logic (Track 3) - validated against a fast mock
     solver so this runs in under a second

The ROS 2 / RViz-dependent nodes (offboard control, RViz visualization,
etc.) need PX4 SITL and ROS 2 installed - see each track's own README
for those.
"""

import sys
import os
import math
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__),
                                '02_fixed_wing_autonomy', 'fixed_wing_autonomy', 'fixed_wing_autonomy'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__),
                                '03_multi_agent_mission', 'multi_agent_mission'))


def section(title):
    print()
    print('=' * 70)
    print(title)
    print('=' * 70)


def check_casadi():
    try:
        import casadi  # noqa: F401
        return True
    except ImportError:
        return False


def run_dubins_demo():
    section('1/4 - Dubins path math (Track 2)')
    from dubins_path import shortest_dubins_path, sample_dubins_path

    start = (0.0, 0.0, 0.0)
    end = (10.0, 5.0, math.pi / 2)
    radius = 2.0

    path = shortest_dubins_path(start, end, radius)
    points = sample_dubins_path(start, path, num_points=20)

    print(f'Shortest path type: {path.path_type}')
    print(f'Total length: {path.total_length:.3f}')
    print(f'Sampled {len(points)} points, arriving at {tuple(round(c, 2) for c in points[-1])}')
    print(f'(target was {end})')


def run_aerodynamics_demo():
    section('2/4 - Aircraft aerodynamics (Track 2)')
    from aircraft_dynamics import AircraftParameters

    params = AircraftParameters(
        cruise_speed=16.0, min_speed=11.0, max_speed=22.0,
        max_bank_deg=40.0, max_climb_rate=3.0, max_descent_rate=4.0,
        max_accel=1.5, max_decel=2.0,
        mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
        c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
    )
    cl = params.required_lift_coefficient(params.cruise_speed, 0.0)
    print(f'Aspect ratio: {params.aspect_ratio:.2f}')
    print(f'Reynolds number at cruise: {params.reynolds_number(params.cruise_speed):.0f}')
    print(f'Lift-to-drag ratio at cruise: {params.lift_to_drag(cl):.1f}')
    print(f'Stall speed, level flight: {params.stall_speed(0.0):.1f} m/s')
    print(f'Stall speed, max bank turn: {params.stall_speed(params.max_bank_rad):.1f} m/s '
          f'(higher - accelerated stall in a turn)')


def run_trajectory_optimizer_demo():
    section('3/4 - Time-optimal trajectory optimization (Track 2)')
    print('This solves a real nonlinear program with IPOPT - expect a')
    print('few seconds and some solver output below.\n')

    from aircraft_dynamics import AircraftParameters
    from trajectory_optimizer import solve_multi_segment

    params = AircraftParameters(
        cruise_speed=16.0, min_speed=11.0, max_speed=22.0,
        max_bank_deg=40.0, max_climb_rate=3.0, max_descent_rate=4.0,
        max_accel=1.5, max_decel=2.0,
        mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
        c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
    )

    waypoints = [
        (0.0,   0.0,   -30.0, math.radians(30),  16.0),
        (70.0,  40.0,  -35.0, math.radians(30),  16.0),
        (100.0, 110.0, -45.0, math.radians(110), 16.0),
        (30.0,  90.0,  -30.0, math.radians(210), 16.0),
        (0.0,   0.0,   -30.0, math.radians(250), 16.0),
    ]
    obstacles = [
        (30.0, 20.0, 6.0), (60.0, 70.0, 5.0), (90.0, 40.0, 5.5),
        (80.0, 120.0, 6.0), (40.0, 110.0, 5.0), (10.0, 60.0, 4.0),
    ]

    t0 = time.time()
    result = solve_multi_segment(waypoints, params, obstacles=obstacles,
                                 num_intervals=40, verbose=False)
    elapsed = time.time() - t0

    print()
    if result['success']:
        print(f"SOLVED in {elapsed:.1f}s wall-clock - total flight time: {result['total_time']:.2f}s")
        for i, seg in enumerate(result['segments']):
            splits = seg.get('split_count', 0)
            note = f' ({splits} automatic split(s) needed)' if splits else ''
            print(f'  segment {i}: {seg["time"]:.2f}s{note}')
    else:
        print(f"FAILED at segment {result['failed_index']} - this shouldn't happen "
              f"on this course; please open an issue if you see this.")


def run_mission_demo():
    section('4/4 - Multi-agent mission logic (Track 3, mocked solver)')
    print('Runs against a fast fake solver instead of real IPOPT, so this')
    print('checks the mission LOGIC (waypoint setup, phase stitching, frame')
    print('generation) in under a second. See 03_multi_agent_mission/ to')
    print('run it for real against ROS 2 + RViz.\n')

    import types
    fake_swarm_optimizer = types.ModuleType('swarm_optimizer')

    def fake_solve_swarm(starts, wp_lists, params, obstacles=None, moving_obstacles=None,
                         min_separation=8.0, num_nodes_total=30, w_time=1.0, w_energy=0.0,
                         formation_pairs=None, verbose=False):
        vehicles = []
        total_time = 1.0
        for start, wps in zip(starts, wp_lists):
            target = wps[-1]
            dist = math.hypot(target[0] - start[0], target[1] - start[1])
            speed = max(start[4], 5.0)
            total_time = max(1.0, dist / speed)
            N = 10
            traj = [(start[0] + (k / N) * (target[0] - start[0]),
                    start[1] + (k / N) * (target[1] - start[1]),
                    start[2] + (k / N) * (target[2] - start[2]),
                    start[3], speed) for k in range(N + 1)]
            vehicles.append({'trajectory': traj, 'controls': [(0.0, 0.0, 0.0)] * N,
                             'energy_j': 50.0 * total_time})
        return {'success': True, 'total_time': total_time, 'total_energy_j': 100.0, 'vehicles': vehicles}

    def fake_solve_swarm_independent_time(starts, wp_lists, params, num_nodes_per_leg=12,
                                          guess_config=None, verbose=False, **kwargs):
        result = fake_solve_swarm(starts, wp_lists, params)
        for v in result['vehicles']:
            v['total_time'] = result['total_time']
        return result

    fake_swarm_optimizer.solve_swarm = fake_solve_swarm
    fake_swarm_optimizer.solve_swarm_independent_time = fake_solve_swarm_independent_time
    sys.modules['multi_agent_mission.swarm_optimizer'] = fake_swarm_optimizer

    from multi_agent_mission.mission import SimpleMission

    class FakeParams:
        cruise_speed = 16.0
        min_speed = 11.0
        max_speed = 22.0

    mission = SimpleMission(FakeParams(), base_point=(0.0, 0.0, -30.0))
    result = mission.solve(log=lambda m: None)
    frames = mission.generate_frames(densify_fn=None, fine_dt=1.0)

    print(f'Vehicles: {mission.vehicle_names}')
    print(f'Mission solved: {result["success"]}')
    print(f'Frames generated: {len(frames)}')


def main():
    print('Autonomous UAV Autonomy Stack - Quick Start')
    print('Running every algorithm that needs no ROS 2, PX4, or Gazebo.')

    if not check_casadi():
        print()
        print('CasADi is not installed. Run:')
        print('    pip install casadi')
        sys.exit(1)

    run_dubins_demo()
    run_aerodynamics_demo()
    run_trajectory_optimizer_demo()
    run_mission_demo()

    section('Done')
    print('For the ROS 2 / RViz visualizations, see the README in each track folder.')


if __name__ == '__main__':
    main()
