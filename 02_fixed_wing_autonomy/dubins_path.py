#!/usr/bin/env python3
"""Pure Dubins path math - no ROS dependencies, independently testable.

A Dubins path is the provably shortest path between two (x, y, heading)
poses for a vehicle that moves forward at constant speed with a minimum
turning radius (Dubins, 1957) - the correct abstraction for fixed-wing
aircraft, which cannot hover or turn in place.

Six path types exist, split into two families:
  CSC (curve-straight-curve): LSL, RSR, LSR, RSL
  CCC (curve-curve-curve):    RLR, LRL
The shortest overall path is whichever of these six is valid and shortest
for the given start/end poses and turning radius.
"""

import math

TWO_PI = 2.0 * math.pi


def mod2pi(angle):
    """Wrap an angle into [0, 2*pi)."""
    return angle % TWO_PI


def normalize_angle(angle):
    """Wrap an angle into [-pi, pi)."""
    return (angle + math.pi) % TWO_PI - math.pi


class DubinsPath:
    def __init__(self, path_type, seg_lengths, radius):
        self.path_type = path_type       # e.g. "LSL"
        self.seg_lengths = seg_lengths   # (t, p, q) - normalized segment lengths
        self.radius = radius

    @property
    def total_length(self):
        return sum(self.seg_lengths) * self.radius


def _lsl(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = 2 + d * d - 2 * c_ab + 2 * d * (sa - sb)
    if tmp < 0:
        return None
    p = math.sqrt(tmp)
    tmp_t = math.atan2(cb - ca, d + sa - sb)
    t = mod2pi(-alpha + tmp_t)
    q = mod2pi(beta - tmp_t)
    return (t, p, q)


def _rsr(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = 2 + d * d - 2 * c_ab + 2 * d * (sb - sa)
    if tmp < 0:
        return None
    p = math.sqrt(tmp)
    tmp_t = math.atan2(ca - cb, d - sa + sb)
    t = mod2pi(alpha - tmp_t)
    q = mod2pi(-beta + tmp_t)
    return (t, p, q)


def _lsr(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = -2 + d * d + 2 * c_ab + 2 * d * (sa + sb)
    if tmp < 0:
        return None
    p = math.sqrt(tmp)
    tmp_t = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
    t = mod2pi(-alpha + tmp_t)
    q = mod2pi(-mod2pi(beta) + tmp_t)
    return (t, p, q)


def _rsl(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = d * d - 2 + 2 * c_ab - 2 * d * (sa + sb)
    if tmp < 0:
        return None
    p = math.sqrt(tmp)
    tmp_t = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
    t = mod2pi(alpha - tmp_t)
    q = mod2pi(beta - tmp_t)
    return (t, p, q)


def _rlr(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = (6.0 - d * d + 2 * c_ab + 2 * d * (sa - sb)) / 8.0
    if abs(tmp) > 1:
        return None
    p = mod2pi(TWO_PI - math.acos(tmp))
    t = mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
    q = mod2pi(alpha - beta - t + p)
    return (t, p, q)


def _lrl(alpha, beta, d):
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)

    tmp = (6.0 - d * d + 2 * c_ab + 2 * d * (sb - sa)) / 8.0
    if abs(tmp) > 1:
        return None
    p = mod2pi(TWO_PI - math.acos(tmp))
    t = mod2pi(-alpha - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
    q = mod2pi(mod2pi(beta) - alpha - t + p)
    return (t, p, q)


_PATH_FUNCTIONS = {
    'LSL': _lsl,
    'RSR': _rsr,
    'LSR': _lsr,
    'RSL': _rsl,
    'RLR': _rlr,
    'LRL': _lrl,
}


def shortest_dubins_path(start_pose, end_pose, radius):
    """start_pose, end_pose = (x, y, theta_radians). radius = min turning
    radius. Returns the shortest valid DubinsPath by trying all six
    primitives and keeping the shortest one that's geometrically valid."""
    x1, y1, theta1 = start_pose
    x2, y2, theta2 = end_pose

    dx = x2 - x1
    dy = y2 - y1
    d = math.hypot(dx, dy) / radius

    theta = math.atan2(dy, dx)
    alpha = normalize_angle(theta1 - theta)
    beta = normalize_angle(theta2 - theta)

    best_path = None
    for name, func in _PATH_FUNCTIONS.items():
        result = func(alpha, beta, d)
        if result is None:
            continue
        candidate = DubinsPath(name, result, radius)
        if best_path is None or candidate.total_length < best_path.total_length:
            best_path = candidate

    return best_path


def sample_dubins_path(start_pose, path, num_points=50):
    """Generate (x, y, theta) points along a DubinsPath, for collision
    checking or visualization."""
    x, y, theta = start_pose
    radius = path.radius
    t, p, q = path.seg_lengths
    segment_types = list(path.path_type)
    segment_lengths = [t, p, q]

    points = [(x, y, theta)]
    total_len = sum(segment_lengths)
    if total_len <= 0:
        return points

    step = total_len / num_points

    for seg_type, seg_len in zip(segment_types, segment_lengths):
        traveled = 0.0
        while traveled < seg_len:
            ds = min(step, seg_len - traveled)
            if seg_type == 'S':
                x += ds * radius * math.cos(theta)
                y += ds * radius * math.sin(theta)
            elif seg_type == 'L':
                theta_new = theta + ds
                x += radius * (math.sin(theta_new) - math.sin(theta))
                y += radius * (-math.cos(theta_new) + math.cos(theta))
                theta = theta_new
            elif seg_type == 'R':
                theta_new = theta - ds
                x += radius * (-math.sin(theta_new) + math.sin(theta))
                y += radius * (math.cos(theta_new) - math.cos(theta))
                theta = theta_new
            traveled += ds
            points.append((x, y, theta))

    return points


def pose_after_distance(start_pose, path, distance):
    """Returns the (x, y, theta) pose reached after traveling `distance`
    (real units, not normalized by radius) along the path, clipped to
    the path's total length. Used by RRT*-style planners to steer a
    fixed step length along an exact Dubins connection."""
    distance = max(0.0, min(distance, path.total_length))
    x, y, theta = start_pose
    radius = path.radius
    remaining = distance / radius

    segment_types = list(path.path_type)
    segment_lengths = list(path.seg_lengths)

    for seg_type, seg_len in zip(segment_types, segment_lengths):
        travel = min(remaining, seg_len)
        if seg_type == 'S':
            x += travel * radius * math.cos(theta)
            y += travel * radius * math.sin(theta)
        elif seg_type == 'L':
            theta_new = theta + travel
            x += radius * (math.sin(theta_new) - math.sin(theta))
            y += radius * (-math.cos(theta_new) + math.cos(theta))
            theta = theta_new
        elif seg_type == 'R':
            theta_new = theta - travel
            x += radius * (-math.sin(theta_new) + math.sin(theta))
            y += radius * (math.cos(theta_new) - math.cos(theta))
            theta = theta_new

        remaining -= travel
        if remaining <= 1e-9:
            break

    return (x, y, normalize_angle(theta))


def sample_partial_path(start_pose, path, distance, resolution=0.3):
    """Sample points along the path from 0 up to `distance` (real units),
    for collision-checking a truncated/steered Dubins segment."""
    distance = max(0.0, min(distance, path.total_length))
    num_points = max(2, int(distance / resolution))
    step = distance / num_points if num_points > 0 else distance

    points = [start_pose]
    traveled = 0.0
    while traveled < distance - 1e-9:
        ds = min(step, distance - traveled)
        pose = pose_after_distance(start_pose, path, traveled + ds)
        points.append(pose)
        traveled += ds

    return points


if __name__ == '__main__':
    # Self-test: python3 dubins_path.py
    start = (0.0, 0.0, 0.0)
    end = (10.0, 5.0, math.pi / 2)
    radius = 2.0

    path = shortest_dubins_path(start, end, radius)
    print(f'Shortest path type: {path.path_type}')
    print(f'Segment lengths (normalized): {path.seg_lengths}')
    print(f'Total length: {path.total_length:.3f}')

    points = sample_dubins_path(start, path, num_points=20)
    print(f'Sampled {len(points)} points along path')
    print(f'First point: {points[0]}')
    print(f'Last point: {points[-1]}')
    print(f'Expected end: {end}')
