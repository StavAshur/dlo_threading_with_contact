"""Pure math helpers (numpy only, no ROS): segment geometry, rotations and the slow-motion time profile."""
import math

import numpy as np


def _clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, x))


def closest_points_segments(p1, q1, p2, q2):
    """Closest points between the segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection, 5.1.9).

    Returns (c1, c2, s, t): c1 = p1 + s (q1 - p1) on the first segment, c2 = p2 + t (q2 - p2) on the second,
    s and t in [0, 1]. For parallel segments the closest pair is not unique; one of them is returned.
    """
    p1, q1, p2, q2 = (np.asarray(x, dtype=float) for x in (p1, q1, p2, q2))
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = float(d1 @ d1)
    e = float(d2 @ d2)
    f = float(d2 @ r)
    eps = 1e-12
    if a <= eps and e <= eps:
        s = t = 0.0
    elif a <= eps:
        s = 0.0
        t = _clamp(f / e)
    else:
        c = float(d1 @ r)
        if e <= eps:
            t = 0.0
            s = _clamp(-c / a)
        else:
            b = float(d1 @ d2)
            denom = a * e - b * b
            s = _clamp((b * f - c * e) / denom) if denom > 1e-9 * a * e else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t = 0.0
                s = _clamp(-c / a)
            elif t > 1.0:
                t = 1.0
                s = _clamp((b - c) / a)
    return p1 + d1 * s, p2 + d2 * t, s, t


def quat_to_matrix(q):
    """Rotation matrix of the quaternion q = (x, y, z, w)."""
    x, y, z, w = (float(v) for v in q)
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    k = 2.0 / n
    return np.array([
        [1 - k * (y * y + z * z), k * (x * y - z * w), k * (x * z + y * w)],
        [k * (x * y + z * w), 1 - k * (x * x + z * z), k * (y * z - x * w)],
        [k * (x * z - y * w), k * (y * z + x * w), 1 - k * (x * x + y * y)],
    ])


def trapezoid_times(s_values, total, speed, accel):
    """Time at which a motion over the arc length `total` has covered each arc length in `s_values`.

    The motion accelerates at `accel` up to `speed`, cruises, and decelerates symmetrically to rest at `total`
    (triangular profile when the path is too short to reach `speed`). Returns (times, duration).
    """
    s_acc = speed * speed / (2.0 * accel)
    if 2.0 * s_acc > total:
        speed = math.sqrt(accel * total)
        s_acc = total / 2.0
    t_acc = speed / accel
    t_cruise = (total - 2.0 * s_acc) / speed
    duration = 2.0 * t_acc + t_cruise

    def t_of(s):
        s = _clamp(float(s), 0.0, total)
        if s <= s_acc:
            return math.sqrt(2.0 * s / accel)
        if s <= total - s_acc:
            return t_acc + (s - s_acc) / speed
        return duration - math.sqrt(2.0 * (total - s) / accel)

    return [t_of(s) for s in s_values], duration
