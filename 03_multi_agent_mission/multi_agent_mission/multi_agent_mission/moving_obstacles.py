#!/usr/bin/env python3
"""Time-varying obstacle representation for moving-threat avoidance
inside a free-final-time trajectory optimization.

The key technical subtlety this module exists to solve: when total
flight time T is itself a decision variable the solver is still solving
for, a moving obstacle's position at collocation node k cannot be
computed ahead of time in plain Python - it depends on t_k = k*(T/N),
which depends on T. MovingObstacle.position_at_time() is written using
only +, *, and ** operations specifically so it works identically
whether called with a plain Python float (for testing) or a CasADi
symbolic expression built from the decision variable T (inside the
actual solver) - one function serves both, with no duplicated logic.
"""

G = 9.81


class MovingObstacle:
    def __init__(self, x0, y0, z0, vx, vy, vz, radius, az=G):
        """
        x0, y0, z0 : position at t=0 of whichever solve this obstacle is
            used in (NED meters). Not necessarily the object's real-world
            launch instant - just t=0 of the current optimization.
        vx, vy, vz : initial velocity (m/s).
        radius : collision radius (m).
        az : constant acceleration on z. Defaults to +G (NED convention:
            positive z is down) for genuine ballistic motion under
            gravity. Pass az=0.0 for a simple constant-velocity moving
            threat instead (e.g. a ground vehicle) - same class,
            different physics.
        """
        self.x0, self.y0, self.z0 = x0, y0, z0
        self.vx, self.vy, self.vz = vx, vy, vz
        self.az = az
        self.radius = radius

    def position_at_time(self, t):
        """Returns (x, y, z) at time t. Works with both plain Python
        floats and CasADi symbolic expressions for t."""
        x = self.x0 + self.vx * t
        y = self.y0 + self.vy * t
        z = self.z0 + self.vz * t + 0.5 * self.az * (t ** 2)
        return x, y, z
