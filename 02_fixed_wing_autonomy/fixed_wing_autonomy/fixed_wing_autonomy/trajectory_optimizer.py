#!/usr/bin/env python3
"""Time-optimal fixed-wing trajectory optimization via direct collocation
(CasADi + IPOPT).

Fundamentally different from the RRT-based planners: instead of
searching for a path, this formulates the ENTIRE flight as one nonlinear
program - state and control at every discrete time step, connected by
RK4-integrated dynamics - and hands it to a real nonlinear solver to
find the values that satisfy every constraint simultaneously while
minimizing total flight time directly. This is the same class of
technique used in real aerospace trajectory optimization.

=== A real debugging journey, preserved here because the process is
as instructive as the result ===

Multi-segment gate-to-gate trajectories occasionally hit a specific,
well-diagnosed failure: IPOPT would report "converged to a point of
local infeasibility" on a segment requiring a large heading change
(~120 degrees) combined with an altitude climb. Ruled out along the way,
with real evidence, not by guessing:
  - obstacles (measured 15-70m of real clearance on the direct line)
  - the assumed intermediate-gate heading (proven wrong by comparing the
    solver's ACTUAL arrival heading against what was assumed for the
    next segment - it was 76.9 deg, not the assumed 110 deg)
  - naive waypoint splitting (didn't reduce the actual turn severity)

The real cause: the initial guess used straight-line POSITION
interpolation paired with a separately-interpolated HEADING. For a small
turn this is a reasonable approximation; for a ~120 degree turn, the
guessed heading and the guessed direction of motion actively contradict
each other from step one - `_simulate_guess()` below fixes this by
forward-simulating a single physically-consistent guess instead.

`solve_segment_robust()` adds a second, complementary layer: if a direct
solve still fails, it automatically splits the segment at a computed
midpoint and recursively solves each half - turning one very hard
maneuver into two more tractable ones, up to a bounded recursion depth.
"""

import math
import casadi as ca

G = 9.81


def _simulate_guess(start, goal, params, N, T_guess):
    """Forward-simulates a physically-consistent initial guess: steer
    proportionally toward the goal bearing, climb/descend toward the
    goal altitude, accelerate toward cruise speed. See module docstring
    for why this replaced a naive straight-line/separate-heading guess."""
    dt = T_guess / N
    x, y, z, theta, v = start
    states = [(x, y, z, theta, v)]
    controls = []

    for k in range(N):
        bearing = math.atan2(goal[1] - y, goal[0] - x)
        heading_err = ((bearing - theta) + math.pi) % (2 * math.pi) - math.pi
        bank = max(-params.max_bank_rad, min(params.max_bank_rad, heading_err * 1.5))

        remaining = max(T_guess - k * dt, dt)
        climb = max(-params.max_descent_rate,
                    min(params.max_climb_rate, (goal[2] - z) / remaining))

        accel = max(-params.max_decel, min(params.max_accel, params.cruise_speed - v))

        turn_rate = G * math.tan(bank) / max(v, 1.0)
        x += v * math.cos(theta) * dt
        y += v * math.sin(theta) * dt
        z += climb * dt
        theta += turn_rate * dt
        v += accel * dt
        v = max(params.min_speed, min(params.max_speed, v))

        states.append((x, y, z, theta, v))
        controls.append((bank, climb, accel))

    return states, controls


def solve_trajectory(start, goal, params, obstacles=None,
                     num_intervals=50, obstacle_margin=0.5,
                     time_guess=None, warm_start=None, verbose=True,
                     enforce_goal_heading=False):
    """
    start, goal: (x, y, z, theta, v).
    params:      AircraftParameters instance.
    obstacles:   list of (x, y, radius) circles, or None.
    enforce_goal_heading: if False (default), heading at the goal is left
        FREE, letting the solver choose whatever arrival angle sets up
        the next leg well - forcing an arbitrary guessed heading at an
        intermediate gate was a real, proven cause of infeasibility (see
        module docstring). Set True for a final destination where the
        arrival heading genuinely matters.
    warm_start:  optional dict from a previous solve for faster reconvergence.

    Returns dict: success, time, trajectory [(x,y,z,theta,v)...],
    controls [(bank,climb,accel)...], or success=False + error.
    """
    obstacles = obstacles or []
    N = num_intervals

    opti = ca.Opti()

    X = opti.variable(5, N + 1)
    U = opti.variable(3, N)
    T = opti.variable()

    v = X[4, :]
    bank = U[0, :]
    climb = U[1, :]
    accel = U[2, :]

    dt = T / N

    def f(state, control):
        vv = state[4]
        th = state[3]
        bk, cl, ac = control[0], control[1], control[2]
        return ca.vertcat(
            vv * ca.cos(th), vv * ca.sin(th), cl, G * ca.tan(bk) / vv, ac,
        )

    for k in range(N):
        xk, uk = X[:, k], U[:, k]
        k1 = f(xk, uk)
        k2 = f(xk + dt / 2 * k1, uk)
        k3 = f(xk + dt / 2 * k2, uk)
        k4 = f(xk + dt * k3, uk)
        opti.subject_to(X[:, k + 1] == xk + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))

    opti.subject_to(opti.bounded(params.min_speed, v, params.max_speed))
    opti.subject_to(opti.bounded(-params.max_bank_rad, bank, params.max_bank_rad))
    opti.subject_to(opti.bounded(-params.max_descent_rate, climb, params.max_climb_rate))
    opti.subject_to(opti.bounded(-params.max_decel, accel, params.max_accel))
    opti.subject_to(T >= 1.0)

    # Stall: v^2 * cos(bank) >= threshold, enforced at every control node
    stall_threshold = (params.weight_n /
                       (0.5 * params.air_density * params.wing_area * params.c_lmax)) \
                      * (params.stall_margin ** 2)
    for k in range(N):
        opti.subject_to(X[4, k] ** 2 * ca.cos(U[0, k]) >= stall_threshold)

    for (ox, oy, r) in obstacles:
        safe_sq = (r + obstacle_margin) ** 2
        for k in range(N + 1):
            opti.subject_to((X[0, k] - ox) ** 2 + (X[1, k] - oy) ** 2 >= safe_sq)

    # Boundary conditions. Start heading/speed are fixed (continuity from
    # the previous segment). Start and goal POSITION are always fixed.
    # Goal heading is fixed ONLY if the caller wants it - otherwise left
    # free (see enforce_goal_heading docstring above).
    opti.subject_to(X[:, 0] == ca.vertcat(*start))
    opti.subject_to(X[0, N] == goal[0])
    opti.subject_to(X[1, N] == goal[1])
    opti.subject_to(X[2, N] == goal[2])
    if enforce_goal_heading:
        opti.subject_to(X[3, N] == goal[3])

    opti.minimize(T)

    if warm_start is not None:
        opti.set_initial(X, warm_start['X'])
        opti.set_initial(U, warm_start['U'])
        opti.set_initial(T, warm_start['T'])
    else:
        straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
        tg = time_guess or max(2.0, straight / params.cruise_speed)

        guess_states, guess_controls = _simulate_guess(start, goal, params, N, tg)

        for k in range(N + 1):
            gs = guess_states[k]
            opti.set_initial(X[0, k], gs[0])
            opti.set_initial(X[1, k], gs[1])
            opti.set_initial(X[2, k], gs[2])
            opti.set_initial(X[3, k], gs[3])
            opti.set_initial(X[4, k], gs[4])
        for k in range(N):
            gu = guess_controls[k]
            opti.set_initial(U[0, k], gu[0])
            opti.set_initial(U[1, k], gu[1])
            opti.set_initial(U[2, k], gu[2])
        opti.set_initial(T, tg)

    p_opts = {'print_time': False}
    s_opts = {'max_iter': 3000, 'print_level': 5 if verbose else 0,
              'tol': 1e-4, 'acceptable_tol': 1e-3}
    opti.solver('ipopt', p_opts, s_opts)

    try:
        sol = opti.solve()
    except RuntimeError as e:
        try:
            debug_T = float(opti.debug.value(T))
        except Exception:
            debug_T = None
        return {'success': False, 'error': str(e), 'last_time': debug_T}

    trajectory = [tuple(float(sol.value(X[i, k])) for i in range(5)) for k in range(N + 1)]
    controls = [tuple(float(sol.value(U[i, k])) for i in range(3)) for k in range(N)]

    return {
        'success': True,
        'time': float(sol.value(T)),
        'trajectory': trajectory,
        'controls': controls,
        'warm': {'X': sol.value(X), 'U': sol.value(U), 'T': sol.value(T)},
    }


def _interpolate_midpoint(start, goal):
    """Rough intermediate pose for auto-splitting: halfway position and
    altitude, heading pointed toward the goal from that midpoint,
    average speed. This is only a STARTING GUESS for a sub-segment -
    the solver still finds the real optimal path through it."""
    mx = (start[0] + goal[0]) / 2.0
    my = (start[1] + goal[1]) / 2.0
    mz = (start[2] + goal[2]) / 2.0
    heading = math.atan2(goal[1] - my, goal[0] - mx)
    mv = (start[4] + goal[4]) / 2.0
    return (mx, my, mz, heading, mv)


def solve_segment_robust(start, goal, params, obstacles=None,
                         num_intervals=50, obstacle_margin=0.5,
                         enforce_goal_heading=False, max_split_depth=5,
                         _depth=0):
    """Attempts a direct solve first. If it fails, automatically splits
    the segment at an intermediate point and recursively solves each
    half - the automated version of the manual fix that resolved a
    genuinely hard ~120-degree-turn-plus-climb segment during
    development (see module docstring).

    Returns a dict shaped like solve_trajectory's result, but
    'trajectory'/'controls' may be the concatenation of multiple
    sub-solves, and 'split_count' reports how many splits were needed
    (0 = solved directly)."""
    direct = solve_trajectory(
        start, goal, params, obstacles=obstacles,
        num_intervals=num_intervals, obstacle_margin=obstacle_margin,
        verbose=False, enforce_goal_heading=enforce_goal_heading,
    )
    if direct['success']:
        direct['split_count'] = 0
        return direct

    if _depth >= max_split_depth:
        direct['split_count'] = _depth
        direct['error'] = direct.get('error', '') + f' [gave up after {max_split_depth} splits]'
        return direct

    mid = _interpolate_midpoint(start, goal)

    first_half = solve_segment_robust(
        start, mid, params, obstacles=obstacles,
        num_intervals=num_intervals, obstacle_margin=obstacle_margin,
        enforce_goal_heading=False,  # never lock heading at an artificial midpoint
        max_split_depth=max_split_depth, _depth=_depth + 1,
    )
    if not first_half['success']:
        first_half['split_count'] = max(first_half.get('split_count', 0), _depth + 1)
        return first_half

    real_mid_state = first_half['trajectory'][-1]

    second_half = solve_segment_robust(
        real_mid_state, goal, params, obstacles=obstacles,
        num_intervals=num_intervals, obstacle_margin=obstacle_margin,
        enforce_goal_heading=enforce_goal_heading,
        max_split_depth=max_split_depth, _depth=_depth + 1,
    )
    if not second_half['success']:
        second_half['split_count'] = max(second_half.get('split_count', 0), _depth + 1)
        return second_half

    combined_traj = first_half['trajectory'] + second_half['trajectory'][1:]
    combined_ctrl = first_half['controls'] + second_half['controls']
    combined_time = first_half['time'] + second_half['time']
    split_count = max(first_half.get('split_count', 0), second_half.get('split_count', 0)) + 1

    return {
        'success': True,
        'time': combined_time,
        'trajectory': combined_traj,
        'controls': combined_ctrl,
        'split_count': split_count,
    }


def solve_multi_segment(waypoints, params, obstacles=None,
                        num_intervals=40, obstacle_margin=0.5, verbose=False):
    """waypoints: list of (x, y, z, theta, v) poses to visit in order,
    starting with the actual start state. Solves each consecutive pair
    with solve_segment_robust, carrying the true end state of each
    segment forward as the start of the next. Only the FINAL segment's
    arrival heading is locked (see enforce_goal_heading in
    solve_trajectory) - reaching base facing a specific direction
    matters; intermediate gate arrival headings are left for the solver
    to choose.

    Returns dict: success (True if ALL segments solved), segments (list
    of per-segment result dicts), total_time, full_trajectory,
    full_controls, failed_index (None or the first failed segment)."""
    obstacles = obstacles or []
    segments, full_traj, full_ctrl, total_time = [], [], [], 0.0
    current_start = waypoints[0]

    for i in range(len(waypoints) - 1):
        goal = waypoints[i + 1]
        is_last_segment = (i == len(waypoints) - 2)

        seg = solve_segment_robust(
            current_start, goal, params, obstacles=obstacles,
            num_intervals=num_intervals, obstacle_margin=obstacle_margin,
            enforce_goal_heading=is_last_segment,
        )
        if seg.get('split_count', 0) > 0 and verbose:
            print(f'  (leg {i} needed {seg["split_count"]} automatic split(s) to solve)')

        segments.append(seg)

        if not seg['success']:
            return {
                'success': False, 'failed_index': i, 'segments': segments,
                'total_time': total_time, 'full_trajectory': full_traj,
                'full_controls': full_ctrl,
            }

        end_state = seg['trajectory'][-1]
        current_start = end_state

        if full_traj:
            full_traj.extend(seg['trajectory'][1:])
        else:
            full_traj.extend(seg['trajectory'])
        full_ctrl.extend(seg['controls'])
        total_time += seg['time']

    return {
        'success': True, 'failed_index': None, 'segments': segments,
        'total_time': total_time, 'full_trajectory': full_traj,
        'full_controls': full_ctrl,
    }


def _print_report(result, start, goal):
    if not result['success']:
        print(f"FAILED: {result.get('error')}")
        if result.get('last_time') is not None:
            print(f"  (last time iterate: {result['last_time']:.2f}s)")
        return
    traj = result['trajectory']
    print(f"SUCCESS - optimal time: {result['time']:.2f}s")
    print(f"  start:        {tuple(round(c, 1) for c in traj[0])}")
    print(f"  end:          {tuple(round(c, 1) for c in traj[-1])}")
    print(f"  goal target:  {tuple(round(c, 1) for c in goal)}")
    straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
    print(f"  straight-line horizontal dist: {straight:.1f}m")
    print(f"  implied avg ground speed: {straight / result['time']:.1f} m/s")
    speeds = [s[4] for s in traj]
    print(f"  speed range along path: {min(speeds):.1f} - {max(speeds):.1f} m/s")


if __name__ == '__main__':
    from aircraft_dynamics import AircraftParameters

    params = AircraftParameters(
        cruise_speed=16.0, min_speed=11.0, max_speed=22.0,
        max_bank_deg=40.0, max_climb_rate=3.0, max_descent_rate=4.0,
        max_accel=1.5, max_decel=2.0,
        mass_kg=3.0, wing_area_m2=0.55, wingspan_m=2.0,
        c_d0=0.03, oswald_efficiency=0.8, c_lmax=1.4,
    )

    start = (0.0, 0.0, -30.0, 0.0, params.cruise_speed)
    goal = (70.0, 40.0, -35.0, 0.0, params.cruise_speed)

    print('=== Test 1: no obstacles ===')
    r1 = solve_trajectory(start, goal, params, obstacles=None,
                          num_intervals=50, verbose=False)
    _print_report(r1, start, goal)

    print('\n=== Test 2: one obstacle blocking the direct line ===')
    obstacles = [(35.0, 20.0, 8.0)]
    r2 = solve_trajectory(start, goal, params, obstacles=obstacles,
                          num_intervals=50, verbose=False)
    _print_report(r2, start, goal)
    if r2['success']:
        min_clear = min(math.hypot(s[0] - 35.0, s[1] - 20.0) for s in r2['trajectory'])
        print(f"  closest approach to obstacle center: {min_clear:.1f}m (radius was 8.0m)")
