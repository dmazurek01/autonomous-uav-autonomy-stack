#!/usr/bin/env python3
"""Multi-vehicle trajectory optimization via direct collocation (CasADi + IPOPT).

This module contains two solver variants, reflecting a real architectural
lesson learned during development (see the project's lessons-learned
document for the full account):

  solve_swarm(...)
      All vehicles share ONE common time grid (one free total flight time
      T). This is what makes real-time pairwise separation constraints and
      the formation-flight energy model well-defined - "node k" means the
      same physical instant for every vehicle. The tradeoff: every vehicle
      is forced to complete its own route within that same shared
      duration, which becomes a genuine (unfixable) infeasibility if
      vehicles' path lengths differ substantially.

  solve_swarm_independent_time(...)
      Each vehicle gets its own free flight time. This removes the
      shared-duration constraint entirely, at the cost of not enforcing
      real-time separation (vehicles no longer share a common time axis).
      Used for legs where vehicles genuinely diverge to different
      destinations and real-time collision risk is negligible.

In the multi-agent mission (see mission.py), both are used together: a short
initial formation-flying leg uses solve_swarm() (vehicles are close
together and share a comparable, short duration - the shared-time
approach is appropriate and lets us apply the real formation-energy
model), followed by a diverging leg solved with
solve_swarm_independent_time() once the vehicles have distinct,
independent destinations.

Formation-flight energy model
------------------------------
The energy objective is built from real aerodynamic theory, not an
arbitrary reward:

    C_L  = W / (0.5 * rho * v^2 * S * cos(bank))          [required lift coefficient]
    C_Di = C_L^2 / (pi * e * AR)                           [induced drag coefficient]
    C_D  = C_D0 + C_Di                                     [total drag polar]
    Drag = 0.5 * rho * v^2 * S * C_D
    P_aero = Drag * v
    P_grav = m * g * climb_rate
    Energy = integral(P_aero + P_grav) dt

Formation flight (a follower positioned in a leader's wingtip-vortex
wake) can only ever reduce the INDUCED drag term - never parasitic drag,
which is a property of the airframe in undisturbed air. This is modeled
as a smooth Gaussian "wake proximity" function of the follower's position
relative to the leader's heading-aligned reference frame, scaling a
maximum induced-drag reduction fraction (eta_max, literature-informed at
~0.30 based on published extended-formation-flight fuel-savings studies).

The Gaussian width is intentionally wider than the literal physical wake
region - a narrow Gaussian creates a vanishing-gradient problem for the
solver whenever vehicles start further apart than the Gaussian's width,
giving it no usable signal to follow toward the formation position. This
is a numerical-conditioning choice, not a claim about the physical wake's
true extent.
"""

import math
import casadi as ca

G = 9.81


def _normalize_params(params, n_vehicles):
    """Allows a single shared AircraftParameters instance or a per-vehicle
    list, supporting heterogeneous fleets."""
    if isinstance(params, list):
        assert len(params) == n_vehicles, 'params list must match vehicle count'
        return params
    return [params] * n_vehicles


def _allocate_nodes(num_legs, N_total):
    """Splits a vehicle's total node budget evenly across its legs, with
    any remainder going to the final leg."""
    base = N_total // num_legs
    counts = [base] * num_legs
    counts[-1] += N_total - base * num_legs
    return counts


def _simulate_leg_guess(start_state5, target_xyz, params, num_steps, leg_time,
                        turn_direction='auto', speed_target=None):
    """Forward-simulates a dynamically-consistent initial guess for one
    leg, instead of a naive straight-line-position-plus-constant-heading
    guess. A constant-heading guess badly mismatches the real dynamics
    whenever a leg requires an actual turn, and can trap a gradient-based
    solver in a bad region even when a real solution exists nearby.

    turn_direction: 'auto' takes the shortest angular turn each step;
    'ccw'/'cw' force a specific rotation sense - useful as an alternate
    initial guess when the shortest-turn guess sits in an infeasible
    basin (this is the mechanism behind this project's multi-start
    recovery strategy).
    speed_target: the guess accelerates/decelerates toward this speed
    instead of always assuming cruise.
    """
    if num_steps <= 0:
        return [start_state5]
    dt = leg_time / num_steps
    x, y, z, theta, v = start_state5
    states = [(x, y, z, theta, v)]
    speed_goal = speed_target if speed_target is not None else params.cruise_speed

    for _ in range(num_steps):
        bearing = math.atan2(target_xyz[1] - y, target_xyz[0] - x)
        heading_err = ((bearing - theta) + math.pi) % (2 * math.pi) - math.pi
        if turn_direction == 'ccw' and heading_err < 0:
            heading_err += 2 * math.pi
        elif turn_direction == 'cw' and heading_err > 0:
            heading_err -= 2 * math.pi
        bank = max(-params.max_bank_rad, min(params.max_bank_rad, heading_err * 1.5))

        remaining = max(leg_time - (len(states)) * dt, dt)
        climb = max(-params.max_descent_rate,
                    min(params.max_climb_rate, (target_xyz[2] - z) / remaining))
        accel = max(-params.max_decel, min(params.max_accel, speed_goal - v))

        turn_rate = G * math.tan(bank) / max(v, 1.0)
        x += v * math.cos(theta) * dt
        y += v * math.sin(theta) * dt
        z += climb * dt
        theta += turn_rate * dt
        v += accel * dt
        v = max(params.min_speed, min(params.max_speed, v))
        states.append((x, y, z, theta, v))

    return states


def solve_swarm(vehicle_start_states, vehicle_waypoint_lists, params,
                obstacles=None, moving_obstacles=None,
                min_separation=8.0, num_nodes_total=30,
                obstacle_margin=1.0,
                w_time=1.0, w_energy=0.0,
                formation_pairs=None, max_induced_drag_reduction=0.30,
                formation_offset_back=None, formation_offset_lateral=None,
                guess_config=None, verbose=False):
    """Shared-time-grid multi-vehicle solve. See module docstring for
    when to use this vs. solve_swarm_independent_time.

    Parameters
    ----------
    vehicle_start_states : list of (x, y, z, theta, v) tuples, one per vehicle.
    vehicle_waypoint_lists : list of per-vehicle waypoint lists, each a
        list of (x, y, z) POSITION-ONLY targets to visit in order. Heading
        and speed at every waypoint are left free for the solver to
        choose - this is what allows it to discover, for example, that
        arriving at an intermediate point slightly slower sets up a
        faster subsequent turn.
    params : a single AircraftParameters instance, or a per-vehicle list.
    min_separation : hard minimum distance (m) enforced between every
        pair of vehicles at every shared time node (excluding node 0,
        which is each vehicle's actual current state and cannot be
        changed by the solver - see the "why start at k=1" note below).
    w_time, w_energy : objective weights. w_energy=0.0 reproduces pure
        time-optimal behavior with the energy calculation still returned
        for reporting, but with zero influence on the solved path.
    formation_pairs : list of (leader_index, follower_index) tuples.
        Only listed followers receive an induced-drag reduction, and
        only relative to their specifically assigned leader.
    guess_config : optional dict of {vehicle_index: {...}} overrides for
        _simulate_leg_guess, used for multi-start recovery attempts.

    Returns
    -------
    dict with 'success', and on success: 'total_time', 'total_energy_j',
    and 'vehicles' (list of per-vehicle dicts with 'trajectory',
    'controls', 'energy_j').
    """
    n_vehicles = len(vehicle_start_states)
    assert len(vehicle_waypoint_lists) == n_vehicles
    params_list = _normalize_params(params, n_vehicles)
    obstacles = obstacles or []
    formation_pairs = formation_pairs or []
    N = num_nodes_total

    ref_wingspan = params_list[0].wingspan
    if formation_offset_back is None:
        formation_offset_back = 3.0 * ref_wingspan
    if formation_offset_lateral is None:
        formation_offset_lateral = 0.9 * (ref_wingspan / 2.0)
    # Deliberately wide - see module docstring on the vanishing-gradient
    # rationale for this numerical-conditioning choice.
    sigma_back = 2.0 * ref_wingspan
    sigma_lat = 2.5 * ref_wingspan
    sigma_alt = 1.5 * ref_wingspan

    follower_to_leader = {j: i for (i, j) in formation_pairs}

    opti = ca.Opti()
    T = opti.variable()

    def f(state, control):
        """Point-mass fixed-wing dynamics: state = (x, y, z, heading, speed),
        control = (bank, climb_rate, accel)."""
        vv, th = state[4], state[3]
        bk, cl, ac = control[0], control[1], control[2]
        return ca.vertcat(vv * ca.cos(th), vv * ca.sin(th), cl,
                          G * ca.tan(bk) / vv, ac)

    vehicles = []
    for vi in range(n_vehicles):
        p = params_list[vi]
        waypoints = vehicle_waypoint_lists[vi]
        num_legs = len(waypoints)
        nodes_per_leg = _allocate_nodes(num_legs, N)

        X = opti.variable(5, N + 1)
        U = opti.variable(3, N)
        dt = T / N

        node = 0
        leg_end_nodes = []
        for leg_i in range(num_legs):
            for _ in range(nodes_per_leg[leg_i]):
                # 4th-order Runge-Kutta integration constraint between
                # every consecutive pair of collocation nodes.
                xk, uk = X[:, node], U[:, node]
                k1 = f(xk, uk)
                k2 = f(xk + dt / 2 * k1, uk)
                k3 = f(xk + dt / 2 * k2, uk)
                k4 = f(xk + dt * k3, uk)
                opti.subject_to(X[:, node + 1] == xk + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
                node += 1
            leg_end_nodes.append(node)

        opti.subject_to(opti.bounded(p.min_speed, X[4, :], p.max_speed))
        opti.subject_to(opti.bounded(-p.max_bank_rad, U[0, :], p.max_bank_rad))
        opti.subject_to(opti.bounded(-p.max_descent_rate, U[1, :], p.max_climb_rate))
        opti.subject_to(opti.bounded(-p.max_decel, U[2, :], p.max_accel))

        # Accelerated-stall constraint: in a banked turn, required lift
        # (and therefore required C_L) increases as L = W / cos(bank).
        # This enforces the real minimum safe speed at every bank angle,
        # derived directly from the lift equation - not an arbitrary
        # speed floor.
        stall_threshold = (p.weight_n / (0.5 * p.air_density * p.wing_area * p.c_lmax)) \
            * (p.stall_margin ** 2)
        for k in range(N):
            opti.subject_to(X[4, k] ** 2 * ca.cos(U[0, k]) >= stall_threshold)

        for (ox, oy, r) in obstacles:
            safe_sq = (r + obstacle_margin) ** 2
            for k in range(N + 1):
                opti.subject_to((X[0, k] - ox) ** 2 + (X[1, k] - oy) ** 2 >= safe_sq)

        for mob in (moving_obstacles or []):
            # The obstacle's position is expressed SYMBOLICALLY in terms
            # of the shared decision variable T, so avoidance genuinely
            # accounts for whatever mission duration the solver settles
            # on - not a value computed ahead of time.
            safe_sq_moving = (mob.radius + obstacle_margin) ** 2
            for k in range(N + 1):
                t_k = k * dt
                ox_t, oy_t, oz_t = mob.position_at_time(t_k)
                opti.subject_to(
                    (X[0, k] - ox_t) ** 2 + (X[1, k] - oy_t) ** 2 + (X[2, k] - oz_t) ** 2
                    >= safe_sq_moving
                )

        opti.subject_to(X[:, 0] == ca.vertcat(*vehicle_start_states[vi]))
        for leg_i, wp in enumerate(waypoints):
            end_node = leg_end_nodes[leg_i]
            opti.subject_to(X[0, end_node] == wp[0])
            opti.subject_to(X[1, end_node] == wp[1])
            opti.subject_to(X[2, end_node] == wp[2])
            # Heading and speed at intermediate/final waypoints are left
            # free, letting the solver discover speed/heading tradeoffs
            # rather than forcing an arbitrary arrival condition.

        vehicles.append({'X': X, 'U': U, 'leg_end_nodes': leg_end_nodes, 'params': p})

    opti.subject_to(T >= 1.0)

    # --- Pairwise separation ---
    # Starts at k=1, deliberately NOT k=0: node 0 is each vehicle's
    # ACTUAL current state (X[:,0] == start), already fixed by reality
    # and not something the solver can change. Constraining it would
    # make the problem impossible whenever two real vehicles happen to
    # already be closer than min_separation at the instant a solve
    # begins - separation should only ever govern the future the solver
    # actually controls.
    sep_sq = min_separation ** 2
    for i in range(n_vehicles):
        for j in range(i + 1, n_vehicles):
            Xi, Xj = vehicles[i]['X'], vehicles[j]['X']
            for k in range(1, N + 1):
                dx = Xi[0, k] - Xj[0, k]
                dy = Xi[1, k] - Xj[1, k]
                dz = Xi[2, k] - Xj[2, k]
                opti.subject_to(dx ** 2 + dy ** 2 + dz ** 2 >= sep_sq)

    # --- Real energy objective ---
    dt_expr = T / N
    total_energy = 0.0
    per_vehicle_energy_exprs = []

    for vi in range(n_vehicles):
        p = params_list[vi]
        X, U = vehicles[vi]['X'], vehicles[vi]['U']
        leader_idx = follower_to_leader.get(vi, None)
        vehicle_energy = 0.0

        for k in range(N):
            v = X[4, k]
            bank = U[0, k]
            climb_ctrl = U[1, k]

            c_l = p.weight_n / (0.5 * p.air_density * (v ** 2) * p.wing_area * ca.cos(bank))
            c_di_base = (c_l ** 2) / (math.pi * p.oswald_efficiency * p.aspect_ratio)

            if leader_idx is not None:
                Xl = vehicles[leader_idx]['X']
                theta_l = Xl[3, k]
                dx = X[0, k] - Xl[0, k]
                dy = X[1, k] - Xl[1, k]
                dz = X[2, k] - Xl[2, k]
                rel_back = ca.cos(theta_l) * dx + ca.sin(theta_l) * dy
                rel_lat = -ca.sin(theta_l) * dx + ca.cos(theta_l) * dy
                wake_proximity = ca.exp(
                    -((rel_back + formation_offset_back) ** 2) / (2 * sigma_back ** 2)
                    - ((rel_lat - formation_offset_lateral) ** 2) / (2 * sigma_lat ** 2)
                    - (dz ** 2) / (2 * sigma_alt ** 2)
                )
                c_di = c_di_base * (1.0 - max_induced_drag_reduction * wake_proximity)
            else:
                c_di = c_di_base

            c_d = p.c_d0 + c_di
            drag = 0.5 * p.air_density * (v ** 2) * p.wing_area * c_d
            power_aero = drag * v

            # h_dot (true rate of altitude GAIN) = -climb_ctrl, since
            # this model's z axis is NED (altitude = -z).
            h_dot = -climb_ctrl
            power_grav = p.mass_kg * G * h_dot

            vehicle_energy += (power_aero + power_grav) * dt_expr

        per_vehicle_energy_exprs.append(vehicle_energy)
        total_energy += vehicle_energy

    opti.minimize(w_time * T + w_energy * total_energy)

    # --- Initial guess: dynamically-consistent, per-vehicle, per-leg ---
    for vi in range(n_vehicles):
        p = params_list[vi]
        start = vehicle_start_states[vi]
        waypoints = vehicle_waypoint_lists[vi]
        X, U = vehicles[vi]['X'], vehicles[vi]['U']
        leg_end_nodes = vehicles[vi]['leg_end_nodes']

        prev_node, prev_point = 0, start
        guess_theta, guess_v = start[3], start[4]

        for leg_i, wp in enumerate(waypoints):
            end_node = leg_end_nodes[leg_i]
            span = end_node - prev_node

            leg_dist = math.hypot(wp[0] - prev_point[0], wp[1] - prev_point[1])
            bearing = math.atan2(wp[1] - prev_point[1], wp[0] - prev_point[0])
            heading_err = abs(((bearing - guess_theta) + math.pi) % (2 * math.pi) - math.pi)
            # Account for the required TURN, not just straight-line
            # distance - a leg needing a large heading change genuinely
            # takes longer to fly than a straight hop of the same
            # length, since the vehicle must arc around at its real
            # minimum turn radius.
            turn_radius_est = (p.cruise_speed ** 2) / (G * math.tan(p.max_bank_rad))
            extra_arc = turn_radius_est * heading_err
            leg_time_guess = max(1.0, (leg_dist + extra_arc) / max(p.cruise_speed, 1.0)) * 1.15

            cfg = (guess_config or {}).get(vi, {})
            leg_start_state = (prev_point[0], prev_point[1], prev_point[2], guess_theta, guess_v)
            guess_states = _simulate_leg_guess(
                leg_start_state, wp, p, span, leg_time_guess * cfg.get('time_mult', 1.0),
                turn_direction=cfg.get('turn_direction', 'auto'),
                speed_target=cfg.get('speed_target', None),
            )

            for offset in range(span + 1):
                node = prev_node + offset
                if node > N:
                    break
                gs = guess_states[min(offset, len(guess_states) - 1)]
                opti.set_initial(X[0, node], gs[0])
                opti.set_initial(X[1, node], gs[1])
                opti.set_initial(X[2, node], gs[2])
                opti.set_initial(X[3, node], gs[3])
                opti.set_initial(X[4, node], gs[4])

            guess_theta, guess_v = guess_states[-1][3], guess_states[-1][4]
            prev_node, prev_point = end_node, wp

    straight_total = max(
        math.hypot(wl[-1][0] - vs[0], wl[-1][1] - vs[1])
        for vs, wl in zip(vehicle_start_states, vehicle_waypoint_lists)
    )
    opti.set_initial(T, max(2.0, straight_total / params_list[0].cruise_speed))

    p_opts = {'print_time': False}
    s_opts = {'max_iter': 1500, 'print_level': 5 if verbose else 0,
              'tol': 1e-2, 'acceptable_tol': 5e-2, 'acceptable_iter': 3}
    opti.solver('ipopt', p_opts, s_opts)

    try:
        sol = opti.solve()
    except RuntimeError as e:
        return {'success': False, 'error': str(e)}

    result_vehicles = []
    for vi in range(n_vehicles):
        X, U = vehicles[vi]['X'], vehicles[vi]['U']
        traj = [tuple(float(sol.value(X[i, k])) for i in range(5)) for k in range(N + 1)]
        ctrl = [tuple(float(sol.value(U[i, k])) for i in range(3)) for k in range(N)]
        result_vehicles.append({
            'trajectory': traj,
            'controls': ctrl,
            'leg_end_nodes': vehicles[vi]['leg_end_nodes'],
            'energy_j': float(sol.value(per_vehicle_energy_exprs[vi])),
        })

    return {
        'success': True,
        'total_time': float(sol.value(T)),
        'total_energy_j': float(sol.value(total_energy)),
        'vehicles': result_vehicles,
    }


def solve_swarm_independent_time(vehicle_start_states, vehicle_waypoint_lists, params,
                                  moving_obstacles=None, obstacle_margin=1.0,
                                  num_nodes_per_leg=12, guess_config=None, verbose=False):
    """Each vehicle gets its OWN free total flight time, instead of every
    vehicle being forced onto one shared duration.

    Why this exists: solve_swarm()'s shared-T design forces every vehicle
    to complete its entire route in the exact same duration. If path
    lengths differ substantially between vehicles (a long patrol route
    vs. short point-to-point trips), matching one shared T forces at
    least one vehicle's required speed outside its physical
    [min_speed, max_speed] bounds - a genuine infeasibility that no
    amount of solver resolution or initial-guess tuning can fix, because
    it is a real mathematical contradiction, not a hard-to-find local
    optimum.

    Tradeoff: with independent T per vehicle, "node k" no longer
    corresponds to the same real instant across different vehicles, so
    real-time pairwise separation is NOT enforced here. This is a fair
    tradeoff specifically when vehicles only share space briefly (e.g.
    at a common launch point, excluded from any distance check) before
    diverging to genuinely different areas.
    """
    n_vehicles = len(vehicle_start_states)
    opti = ca.Opti()
    T = opti.variable(n_vehicles)

    def f(state, control):
        vv, th = state[4], state[3]
        bk, cl, ac = control[0], control[1], control[2]
        return ca.vertcat(vv * ca.cos(th), vv * ca.sin(th), cl,
                          G * ca.tan(bk) / vv, ac)

    vehicles = []
    for vi in range(n_vehicles):
        p = params if not isinstance(params, list) else params[vi]
        start = vehicle_start_states[vi]
        waypoints = vehicle_waypoint_lists[vi]
        num_legs = len(waypoints)
        N = num_nodes_per_leg * num_legs

        X = opti.variable(5, N + 1)
        U = opti.variable(3, N)
        dt = T[vi] / N

        for k in range(N):
            xk, uk = X[:, k], U[:, k]
            k1 = f(xk, uk)
            k2 = f(xk + dt / 2 * k1, uk)
            k3 = f(xk + dt / 2 * k2, uk)
            k4 = f(xk + dt * k3, uk)
            opti.subject_to(X[:, k + 1] == xk + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))

        opti.subject_to(opti.bounded(p.min_speed, X[4, :], p.max_speed))
        opti.subject_to(opti.bounded(-p.max_bank_rad, U[0, :], p.max_bank_rad))
        opti.subject_to(opti.bounded(-p.max_descent_rate, U[1, :], p.max_climb_rate))
        opti.subject_to(opti.bounded(-p.max_decel, U[2, :], p.max_accel))
        opti.subject_to(T[vi] >= 1.0)

        stall_threshold = (p.weight_n / (0.5 * p.air_density * p.wing_area * p.c_lmax)) \
            * (p.stall_margin ** 2)
        for k in range(N):
            opti.subject_to(X[4, k] ** 2 * ca.cos(U[0, k]) >= stall_threshold)

        for mob in (moving_obstacles or []):
            safe_sq = (mob.radius + obstacle_margin) ** 2
            for k in range(N + 1):
                t_k = k * dt
                ox_t, oy_t, oz_t = mob.position_at_time(t_k)
                opti.subject_to((X[0, k] - ox_t) ** 2 + (X[1, k] - oy_t) ** 2 + (X[2, k] - oz_t) ** 2 >= safe_sq)

        opti.subject_to(X[:, 0] == ca.vertcat(*start))
        leg_end_nodes = []
        for leg_i, wp in enumerate(waypoints):
            end_node = (leg_i + 1) * num_nodes_per_leg
            opti.subject_to(X[0, end_node] == wp[0])
            opti.subject_to(X[1, end_node] == wp[1])
            opti.subject_to(X[2, end_node] == wp[2])
            leg_end_nodes.append(end_node)

        vehicles.append({'X': X, 'U': U, 'N': N, 'leg_end_nodes': leg_end_nodes,
                         'params': p, 'start': start, 'waypoints': waypoints})

    opti.minimize(ca.sum1(T))

    for vi in range(n_vehicles):
        v = vehicles[vi]
        p, start, waypoints = v['params'], v['start'], v['waypoints']
        X, N = v['X'], v['N']
        cfg = (guess_config or {}).get(vi, {})
        speed_target = cfg.get('speed_target', p.cruise_speed)

        prev_point, prev_node, total_time_guess = start, 0, 0.0
        for leg_i, wp in enumerate(waypoints):
            end_node = v['leg_end_nodes'][leg_i]
            span = end_node - prev_node
            leg_dist = math.hypot(wp[0] - prev_point[0], wp[1] - prev_point[1])
            leg_time = max(1.0, leg_dist / max(speed_target, 1.0))
            bearing = math.atan2(wp[1] - prev_point[1], wp[0] - prev_point[0])
            for offset in range(span + 1):
                node = prev_node + offset
                frac = offset / span if span > 0 else 1.0
                opti.set_initial(X[0, node], prev_point[0] + frac * (wp[0] - prev_point[0]))
                opti.set_initial(X[1, node], prev_point[1] + frac * (wp[1] - prev_point[1]))
                opti.set_initial(X[2, node], prev_point[2] + frac * (wp[2] - prev_point[2]))
                opti.set_initial(X[3, node], bearing)
                opti.set_initial(X[4, node], speed_target)
            total_time_guess += leg_time
            prev_node, prev_point = end_node, wp
        opti.set_initial(T[vi], total_time_guess)

    p_opts = {'print_time': False}
    s_opts = {'max_iter': 1500, 'print_level': 5 if verbose else 0,
              'tol': 1e-2, 'acceptable_tol': 5e-2, 'acceptable_iter': 3}
    opti.solver('ipopt', p_opts, s_opts)

    try:
        sol = opti.solve()
    except RuntimeError as e:
        return {'success': False, 'error': str(e)}

    result_vehicles = []
    for vi in range(n_vehicles):
        X, U, N = vehicles[vi]['X'], vehicles[vi]['U'], vehicles[vi]['N']
        traj = [tuple(float(sol.value(X[i, k])) for i in range(5)) for k in range(N + 1)]
        ctrl = [tuple(float(sol.value(U[i, k])) for i in range(3)) for k in range(N)]
        result_vehicles.append({
            'trajectory': traj, 'controls': ctrl,
            'total_time': float(sol.value(T[vi])),
            'energy_j': 0.0,  # not modeled in this variant - see solve_swarm() for the real energy model
        })

    return {
        'success': True,
        'total_time': max(float(sol.value(T[vi])) for vi in range(n_vehicles)),
        'vehicles': result_vehicles,
    }
