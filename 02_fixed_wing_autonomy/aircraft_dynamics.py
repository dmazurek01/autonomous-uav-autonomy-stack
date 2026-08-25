#!/usr/bin/env python3
"""Simplified fixed-wing point-mass dynamics and aircraft performance
parameters, grounded in real aerodynamic theory (not arbitrary numbers).

Deliberate simplification: climb rate is treated as an independently
controllable variable, not derived from a full thrust/drag/energy
balance. A full energy-based model (where climbing costs speed) is a
natural extension - see the multi-agent track, which does implement one.
"""

import math

G = 9.81


class AircraftParameters:
    """Aerodynamic values below are representative of a small
    (~2m wingspan) fixed-wing UAV - approximate, not a specific real
    aircraft's certified numbers."""

    def __init__(self,
                 cruise_speed=18.0, min_speed=12.0, max_speed=25.0,
                 max_bank_deg=30.0,
                 max_climb_rate=3.0, max_descent_rate=4.0,
                 max_accel=1.5, max_decel=2.0,
                 mass_kg=3.0,
                 wing_area_m2=0.55,
                 wingspan_m=2.0,
                 c_d0=0.03,
                 oswald_efficiency=0.8,
                 c_lmax=1.4,
                 stall_margin=1.15,
                 air_density=1.225,
                 air_viscosity=1.81e-5):
        self.cruise_speed = cruise_speed
        self.min_speed = min_speed
        self.max_speed = max_speed
        self.max_bank_rad = math.radians(max_bank_deg)
        self.max_climb_rate = max_climb_rate
        self.max_descent_rate = max_descent_rate
        self.max_accel = max_accel
        self.max_decel = max_decel

        # --- Aerodynamic / physical parameters ---
        self.mass_kg = mass_kg
        self.weight_n = mass_kg * G
        self.wing_area = wing_area_m2
        self.wingspan = wingspan_m
        self.chord = wing_area_m2 / wingspan_m  # mean aerodynamic chord
        self.c_d0 = c_d0                        # parasitic drag coefficient
        self.oswald_efficiency = oswald_efficiency
        self.c_lmax = c_lmax                    # max lift coefficient before stall
        self.stall_margin = stall_margin        # safety factor above raw stall speed
        self.air_density = air_density
        self.air_viscosity = air_viscosity

    @property
    def aspect_ratio(self):
        return (self.wingspan ** 2) / self.wing_area

    def reynolds_number(self, speed):
        """Re = rho * v * L / mu - characterizes laminar vs turbulent
        flow over the wing, using mean chord as characteristic length."""
        return (self.air_density * speed * self.chord) / self.air_viscosity

    def required_lift_coefficient(self, speed, bank_rad=0.0):
        """C_L needed to generate enough lift at this speed and bank
        angle. In a banked turn, lift must overcome weight AND provide
        centripetal force: L = W / cos(bank)."""
        bank_rad = min(abs(bank_rad), math.radians(85.0))  # avoid cos->0
        required_lift = self.weight_n / math.cos(bank_rad)
        denom = 0.5 * self.air_density * (speed ** 2) * self.wing_area
        if denom <= 1e-6:
            return float('inf')
        return required_lift / denom

    def drag_coefficient(self, c_l):
        """Parabolic drag polar: parasitic drag + lift-induced drag."""
        return self.c_d0 + (c_l ** 2) / (math.pi * self.oswald_efficiency * self.aspect_ratio)

    def lift_to_drag(self, c_l):
        c_d = self.drag_coefficient(c_l)
        if c_d <= 1e-9:
            return 0.0
        return c_l / c_d

    def stall_speed(self, bank_rad=0.0):
        """Minimum flyable speed at a given bank angle. Higher bank
        requires more lift (see required_lift_coefficient), raising the
        speed needed to stay below C_Lmax - the real cause of
        "accelerated stall" in a steep turn."""
        bank_rad = min(abs(bank_rad), math.radians(85.0))
        required_lift = self.weight_n / math.cos(bank_rad)
        denom = 0.5 * self.air_density * self.wing_area * self.c_lmax
        if denom <= 1e-9:
            return float('inf')
        return math.sqrt(required_lift / denom) * self.stall_margin

    def is_flyable(self, speed, bank_rad=0.0):
        """True if the aircraft can maintain this speed/bank combination
        without stalling."""
        return speed >= self.stall_speed(bank_rad)

    def turn_radius(self, speed, bank_rad):
        bank_rad = max(1e-3, min(abs(bank_rad), self.max_bank_rad))
        return (speed ** 2) / (G * math.tan(bank_rad))

    def turn_rate(self, speed, bank_rad):
        """Signed turn rate (rad/s). bank_rad sign gives turn direction."""
        bank_mag = min(abs(bank_rad), self.max_bank_rad)
        sign = 1.0 if bank_rad >= 0 else -1.0
        return sign * (G * math.tan(bank_mag)) / max(speed, 0.1)


class KinodynamicState:
    def __init__(self, x, y, z, theta, v):
        self.x = x
        self.y = y
        self.z = z
        self.theta = theta
        self.v = v

    def as_tuple(self):
        return (self.x, self.y, self.z, self.theta, self.v)

    def copy(self):
        return KinodynamicState(self.x, self.y, self.z, self.theta, self.v)


def simulate_primitive(state, params, bank_rad, climb_rate_cmd, accel_cmd, duration, dt=0.2):
    """Forward-simulate a fixed control input (bank, climb rate, accel)
    for `duration` seconds using simple point-mass equations of motion.
    Returns (final_state, list_of_sampled_states, feasible) - feasible is
    False if the aircraft would stall (required C_L > C_Lmax) at any
    point during this maneuver."""
    s = state.copy()
    climb_rate_cmd = max(-params.max_descent_rate, min(climb_rate_cmd, params.max_climb_rate))
    accel_cmd = max(-params.max_decel, min(accel_cmd, params.max_accel))

    samples = [s.copy()]
    steps = max(1, int(duration / dt))
    feasible = True

    for _ in range(steps):
        turn_rate = params.turn_rate(s.v, bank_rad)
        s.theta += turn_rate * dt
        s.v += accel_cmd * dt
        s.v = max(params.min_speed, min(s.v, params.max_speed))
        s.x += s.v * math.cos(s.theta) * dt
        s.y += s.v * math.sin(s.theta) * dt
        s.z += climb_rate_cmd * dt
        samples.append(s.copy())

        if not params.is_flyable(s.v, bank_rad):
            feasible = False

    return s, samples, feasible


def generate_control_primitives(params):
    """A small discrete set of (bank, climb_rate, accel) combinations to
    try at each RRT extension step - kinodynamic RRT samples/tries
    controls rather than solving for them exactly, since there's no
    closed-form two-point boundary value solution for this dynamics
    model (unlike pure Dubins)."""
    banks = [-params.max_bank_rad, -params.max_bank_rad / 2, 0.0,
             params.max_bank_rad / 2, params.max_bank_rad]
    climbs = [-params.max_descent_rate / 2, 0.0, params.max_climb_rate / 2]
    accels = [-params.max_decel / 2, 0.0, params.max_accel / 2]

    primitives = []
    for b in banks:
        for c in climbs:
            for a in accels:
                primitives.append((b, c, a))
    return primitives
