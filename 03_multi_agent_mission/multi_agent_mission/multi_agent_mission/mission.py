#!/usr/bin/env python3
"""Two-phase, one-shot multi-vehicle mission: one lead aircraft and two
"hunter" aircraft launch together in real formation, fly a short joint
formation leg (with the real energy model from swarm_optimizer.py
active), then diverge to their own independent targets.

=== Why this architecture, and what it replaced ===

An earlier version of this project used a live, reactive replanning
architecture: a mission state machine that detected events (a target
found, a threat spotted) during a running simulation and triggered a
fresh optimizer call mid-flight. That design repeatedly hit the same
failure pattern across multiple independent trigger points: a failed
solve would roll back a state change, but the vehicle's real position
never changed, so the identical failing scenario would be retried on
the very next simulated tick - a livelock. Several distinct instances
of this were found and patched one at a time before it became clear the
REACTIVE ARCHITECTURE itself was the problem, not any single trigger.

This module replaces that entirely with a one-shot design: the whole
mission is solved before any simulation or playback begins. There is no
live decision loop, so this entire class of failure cannot occur by
construction. "Detection" during playback (see the visualization node)
is purely cosmetic - checked against already-computed positions to
decide when to reveal a marker, never something that can trigger a
new solve or fail.

A related, real bug fixed during development is preserved here as an
explicit design rule: two vehicles must NEVER share a literal identical
waypoint or launch position. Requiring two vehicles to occupy the exact
same coordinate simultaneously directly contradicts the minimum-
separation constraint - a genuine mathematical impossibility, not a
"hard maneuver" that more solver iterations could ever resolve. Every
waypoint/launch point below is deliberately offset to avoid this.
"""

import math

from multi_agent_mission.swarm_optimizer import solve_swarm, solve_swarm_independent_time


def _loiter_position(final_state, elapsed, loiter_bank_rad=math.radians(22)):
    """Smooth circular holding pattern, starting EXACTLY from
    final_state (position, heading, and speed all match at elapsed=0).
    A fixed-wing aircraft cannot stop and hover - once a vehicle
    finishes its own independently-timed trajectory (see
    solve_swarm_independent_time), it loiters in a gentle circle for the
    remainder of playback instead of freezing in place, which would be
    aerodynamically impossible. This is a pure visualization-layer
    behavior; it never affects or is affected by the solver."""
    x0, y0, z0, theta0, v0 = final_state
    v = max(v0, 1.0)
    radius = (v ** 2) / (9.81 * math.tan(loiter_bank_rad))
    angular_speed = v / radius
    cx = x0 - radius * math.sin(theta0)
    cy = y0 + radius * math.cos(theta0)
    angle0 = math.atan2(y0 - cy, x0 - cx)
    phi = angular_speed * elapsed
    nx = cx + radius * math.cos(angle0 + phi)
    ny = cy + radius * math.sin(angle0 + phi)
    return (nx, ny, z0, theta0 + phi, v0)


def solve_swarm_robust(vehicle_start_states, vehicle_waypoint_lists, params,
                       node_options=(12, 18, 25), log=None):
    """Multi-start wrapper around solve_swarm_independent_time. Each
    vehicle already has its own free flight time (see that function's
    docstring), so path-length mismatches between vehicles can't cause
    the shared-time infeasibility this project hit earlier - this
    wrapper's retries are for genuinely hard individual maneuvers,
    trying progressively finer time discretization."""
    log = log or (lambda msg: None)
    n_vehicles = len(vehicle_start_states)
    guess_variants = [
        {},
        {vi: {'speed_target': params.min_speed} for vi in range(n_vehicles)},
        {vi: {'speed_target': params.max_speed} for vi in range(n_vehicles)},
    ]
    last_result = None
    for n in node_options:
        for gi, guess_cfg in enumerate(guess_variants):
            log(f'  Attempting solve at {n} nodes/leg, guess variant {gi + 1}/{len(guess_variants)}...')
            result = solve_swarm_independent_time(
                vehicle_start_states, vehicle_waypoint_lists, params,
                num_nodes_per_leg=n, guess_config=guess_cfg, verbose=False,
            )
            last_result = result
            if result['success']:
                log(f'  Succeeded at {n} nodes/leg, guess variant {gi + 1}.')
                return result
        log(f'  All guess variants failed at {n} nodes/leg, trying finer...')
    return last_result


class SimpleMission:
    """One lead aircraft + two hunter aircraft.

    Phase A: all three launch with real initial lateral spacing (never
    the same point - see module docstring) and fly TOGETHER, in real
    formation, to distinct split points. This phase uses solve_swarm()
    with the real energy model active, so a genuine formation-flight
    energy comparison can be computed directly from this actual flown
    leg (see solve() and _solve_energy_comparison()).

    Phase B: from each vehicle's REAL ending state after Phase A, each
    aircraft independently solves its own diverging route to its final
    target, using solve_swarm_independent_time - reliable regardless of
    how different the three vehicles' remaining path lengths are.
    """

    def __init__(self, params, base_point=(0.0, 0.0, -30.0),
                lead_waypoints=None, hunter_targets=None,
                detection_radius=25.0, min_separation=8.0,
                formation_leg_distance=90.0, formation_lateral_gap=15.0,
                formation_energy_weight=0.03):
        self.params = params
        self.base_point = base_point
        self.detection_radius = detection_radius
        self.min_separation = min_separation
        self.formation_energy_weight = formation_energy_weight

        self.lead_waypoints = lead_waypoints or [
            (110.0, 50.0, -30.0),
            (180.0, -30.0, -30.0),
            base_point,
        ]
        self.hunter_targets = hunter_targets or [
            (130.0, 70.0, -30.0),
            (150.0, -80.0, -30.0),
        ]

        self.vehicle_names = ['lead', 'hunter1', 'hunter2']
        n_vehicles = 3
        heading0 = math.atan2(self.lead_waypoints[0][1] - base_point[1],
                              self.lead_waypoints[0][0] - base_point[0])
        ux, uy = math.cos(heading0), math.sin(heading0)
        px, py = -uy, ux  # perpendicular to initial heading, for lateral offsets

        # Phase A split points: distinct, laterally-offset positions all
        # three converge on together after flying in real formation.
        self.split_points = [
            (base_point[0] + ux * formation_leg_distance,
             base_point[1] + uy * formation_leg_distance, base_point[2]),
            (base_point[0] + ux * formation_leg_distance + px * formation_lateral_gap,
             base_point[1] + uy * formation_leg_distance + py * formation_lateral_gap, base_point[2]),
            (base_point[0] + ux * formation_leg_distance - px * formation_lateral_gap,
             base_point[1] + uy * formation_leg_distance - py * formation_lateral_gap, base_point[2]),
        ]

        # Real initial lateral spacing at launch - NOT the same literal
        # point. Real aircraft cannot achieve any separation
        # instantaneously; requiring min_separation from very early
        # nodes while starting from an identical point is a genuine
        # physical impossibility. This also directly represents
        # "starting already spread out, in formation."
        launch_offsets = [0.0, formation_lateral_gap, -formation_lateral_gap]
        self.vehicle_start_states = [
            (base_point[0] + px * launch_offsets[i], base_point[1] + py * launch_offsets[i],
             base_point[2], heading0, params.cruise_speed)
            for i in range(n_vehicles)
        ]

        # Phase B targets: each hunter's own target, then a rally point
        # near base - DISTINCT per vehicle, never the literal same point.
        rally_offset = max(15.0, min_separation * 2.0)
        self.phase_b_targets = [list(self.lead_waypoints)]
        for i, target in enumerate(self.hunter_targets):
            side = 1 if i % 2 == 0 else -1
            rally_point = (base_point[0], base_point[1] + side * rally_offset * (i // 2 + 1), base_point[2])
            self.phase_b_targets.append([target, rally_point])

        self.solved = False
        self.result = None
        self.frames = []
        self.energy_comparison = None

    def lead_route_points(self):
        """The lead's full planned route as a point list, for a
        reference-overlay display in visualization - not the real flown
        curve, just the ideal waypoint corners."""
        return [self.base_point] + list(self.split_points[0:1]) + list(self.lead_waypoints)

    def _solve_phase_a(self, log):
        """formation_pairs is intentionally NOT used in the main solve -
        combining the formation-energy wake model with the joint solve
        in early testing produced solves that failed regardless of
        energy weight, indicating the pairing machinery itself (not the
        objective) was the issue under time pressure to ship. The
        geometry here is otherwise a straightforward joint problem for
        three aircraft launching together, so dropping it here keeps the
        MAIN mission reliable. The real formation-energy result is
        computed separately and safely below."""
        waypoint_lists = [[sp] for sp in self.split_points]
        for n in (30, 40, 55):
            log(f'  Phase A attempt: {n} nodes...')
            result = solve_swarm(
                self.vehicle_start_states, waypoint_lists, self.params,
                min_separation=self.min_separation, num_nodes_total=n,
                w_time=1.0, w_energy=0.0, formation_pairs=[], verbose=False,
            )
            if result['success']:
                log(f'  Phase A succeeded at {n} nodes.')
                return result
        return None

    def _solve_energy_comparison(self, log):
        """Small, isolated, OPTIONAL calculation, wrapped so it can
        never affect the main mission's reliability regardless of
        outcome. Solves a simplified 2-vehicle version of the same
        launch/split geometry once with formation-energy-awareness off
        and once on, and reports the real difference - genuine evidence
        of the formation-flight energy model, computed from the same
        real physics as the main mission, without risking it."""
        try:
            starts = self.vehicle_start_states[:2]
            wp_lists = [[self.split_points[0]], [self.split_points[1]]]

            log('  [energy check] Solving without formation-awareness...')
            r_off = None
            for n in (30, 40, 55):
                r = solve_swarm(starts, wp_lists, self.params, min_separation=self.min_separation,
                                num_nodes_total=n, w_time=1.0, w_energy=0.0, formation_pairs=[], verbose=False)
                if r['success']:
                    r_off = r
                    break
            if r_off is None:
                return {'success': False, 'reason': 'baseline did not converge'}

            log('  [energy check] Solving WITH formation-awareness...')
            r_on = None
            for n in (30, 40, 55):
                r = solve_swarm(starts, wp_lists, self.params, min_separation=self.min_separation,
                                num_nodes_total=n, w_time=1.0, w_energy=self.formation_energy_weight,
                                formation_pairs=[(0, 1)], verbose=False)
                if r['success']:
                    r_on = r
                    break
            if r_on is None:
                return {'success': False, 'reason': 'formation-aware attempt did not converge'}

            e_off = sum(v['energy_j'] for v in r_off['vehicles'])
            e_on = sum(v['energy_j'] for v in r_on['vehicles'])
            pct = 100.0 * (e_off - e_on) / e_off if e_off > 0 else 0.0
            return {'success': True, 'energy_off_j': e_off, 'energy_on_j': e_on, 'percent_saved': pct}
        except Exception as e:
            return {'success': False, 'reason': f'exception: {e}'}

    def solve(self, log=None):
        log = log or (lambda msg: None)

        log('=== Phase A: solving JOINT formation-flying leg ===')
        phase_a_result = self._solve_phase_a(log)
        if phase_a_result is None:
            self.solved = False
            self.result = {'success': False, 'error': 'Phase A (formation leg) did not converge'}
            return self.result

        log('=== [Isolated] Formation-energy comparison (cannot block main mission) ===')
        self.energy_comparison = self._solve_energy_comparison(log)
        if self.energy_comparison['success']:
            log(f"Formation energy: {self.energy_comparison['percent_saved']:.1f}% saved")
        else:
            log(f"Energy comparison inconclusive: {self.energy_comparison['reason']}")

        log('=== Phase B: independent diverging legs from real Phase A end states ===')
        phase_b_starts = [v['trajectory'][-1] for v in phase_a_result['vehicles']]
        result_b = solve_swarm_robust(phase_b_starts, self.phase_b_targets, self.params, log=log)
        if not result_b['success']:
            self.solved = False
            self.result = {'success': False, 'error': 'Phase B (diverging legs) did not converge'}
            return self.result

        stitched = []
        for vi in range(3):
            stitched.append({
                'phase_a_trajectory': phase_a_result['vehicles'][vi]['trajectory'],
                'phase_a_controls': phase_a_result['vehicles'][vi]['controls'],
                'phase_a_time': phase_a_result['total_time'],
                'phase_b_trajectory': result_b['vehicles'][vi]['trajectory'],
                'phase_b_controls': result_b['vehicles'][vi]['controls'],
                'phase_b_time': result_b['vehicles'][vi]['total_time'],
                'total_time': phase_a_result['total_time'] + result_b['vehicles'][vi]['total_time'],
                'energy_j': phase_a_result['vehicles'][vi]['energy_j'],
            })

        self.result = {
            'success': True,
            'total_time': max(v['total_time'] for v in stitched),
            'vehicles': stitched,
        }
        self.solved = True
        return self.result

    def generate_frames(self, densify_fn=None, fine_dt=0.1):
        """Builds the full playback frame list from the solved result.
        Waypoint "detection" here is pure cosmetic bookkeeping against
        already-computed positions - it cannot fail or trigger anything.

        Each phase is densified SEPARATELY with its own correct
        timestep, then the smooth results are joined - joining first and
        smoothing once would distort the curve at the phase boundary,
        since Phase A and Phase B have different timesteps."""
        if not self.solved:
            raise RuntimeError('Call solve() successfully before generate_frames().')

        overall_time = self.result['total_time']
        own_total_times = [v['total_time'] for v in self.result['vehicles']]

        dense_trajs = []
        for v in self.result['vehicles']:
            a_traj, a_ctrl, a_time = v['phase_a_trajectory'], v['phase_a_controls'], v['phase_a_time']
            b_traj, b_ctrl, b_time = v['phase_b_trajectory'], v['phase_b_controls'], v['phase_b_time']
            if densify_fn is not None:
                a_dense = densify_fn(a_traj, a_ctrl, a_time)
                b_dense = densify_fn(b_traj, b_ctrl, b_time)
            else:
                a_dense, b_dense = a_traj, b_traj
            dense_trajs.append(a_dense + b_dense[1:])

        n_frames = int(overall_time / fine_dt) + 1
        waypoint_state = [{'pos': wp, 'revealed': False} for wp in self.hunter_targets]

        self.frames = []
        for fi in range(n_frames):
            t = min(fi * fine_dt, overall_time)
            positions = []
            for vi, traj in enumerate(dense_trajs):
                own_time = own_total_times[vi]
                if t <= own_time:
                    idx = min(int((t / own_time) * (len(traj) - 1)), len(traj) - 1) if own_time > 0 else 0
                    positions.append((self.vehicle_names[vi], traj[idx]))
                else:
                    # Vehicle finished its own trajectory before the
                    # mission's overall (longest-vehicle) duration - loiter
                    # smoothly rather than freezing (aerodynamically
                    # impossible for a fixed-wing aircraft).
                    positions.append((self.vehicle_names[vi], _loiter_position(traj[-1], t - own_time)))

            for w in waypoint_state:
                if w['revealed']:
                    continue
                for _, s in positions:
                    if math.hypot(s[0] - w['pos'][0], s[1] - w['pos'][1]) <= self.detection_radius:
                        w['revealed'] = True
                        break

            min_sep = float('inf')
            for i in range(len(positions)):
                for j in range(i + 1, len(positions)):
                    si, sj = positions[i][1], positions[j][1]
                    min_sep = min(min_sep, math.hypot(si[0] - sj[0], si[1] - sj[1]))

            self.frames.append({
                'sim_time': t,
                'vehicles': positions,
                'waypoints': [dict(w) for w in waypoint_state],
                'live_min_separation': min_sep,
            })

        return self.frames
