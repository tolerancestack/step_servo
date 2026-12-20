"""kinematics.py — 2-link planar SCARA (Push-T rig) forward / inverse kinematics.

Frame (viewed from ABOVE, looking down at the table):
  origin = shoulder axis, +x = the "straight out" calibration pose direction,
  +y = 90 deg counter-clockwise from +x.  Units: mm, radians.
  q1 = shoulder angle of link 1 from +x (CCW positive)
  q2 = elbow angle of link 2 RELATIVE to link 1 (CCW positive); 0 = straight.

The arm is DIRECT DRIVE, so joint angle == motor angle (1 rev = 4096 counts).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class ScaraGeometry:
    l1: float = 150.0            # shoulder axis -> elbow axis (mm)
    l2: float = 150.0            # elbow axis -> pusher centre (mm)
    elbow_sign: int = 1          # +1 / -1: which side the elbow bends to. Fixed, so the arm never flips.
    # stay this far inside full extension (singularity). 10 mm made the calibration
    # pose (arm straight = 350 mm) a 28 deg elbow jump away from the nearest
    # reachable target, which the joint guard rightly refused forever; 2 mm -> ~12 deg.
    r_margin: float = 2.0
    r_min_extra: float = 15.0    # ... and this far outside the |l2-l1| inner hole
    keepout_r: float = 0.0       # extra no-go radius around the shoulder (column), mm; 0 = none
    q1_min: float = math.radians(-92)     # geared rebuild: hard stops -82/+98 (2026-11-22), 5 deg inside
    q1_max: float = math.radians(95)
    q2_limit: float = math.radians(146)   # |q2| <= this; elbow stops ~147/150 (2026-11-22), 5 deg inside the tighter

    @property
    def r_min(self) -> float:
        # the elbow fold limit (q2_limit) sets a larger inner radius than |l2-l1| does
        r_fold = math.sqrt(self.l1 ** 2 + self.l2 ** 2 + 2 * self.l1 * self.l2 * math.cos(self.q2_limit))
        return max(abs(self.l2 - self.l1) + self.r_min_extra, r_fold + 1.0, self.keepout_r)

    @property
    def r_max(self) -> float:
        return self.l1 + self.l2 - self.r_margin


def fk(g: ScaraGeometry, q1: float, q2: float) -> tuple[float, float]:
    x = g.l1 * math.cos(q1) + g.l2 * math.cos(q1 + q2)
    y = g.l1 * math.sin(q1) + g.l2 * math.sin(q1 + q2)
    return x, y


def clamp_xy(g: ScaraGeometry, x: float, y: float) -> tuple[float, float]:
    """Project (x, y) radially into the reachable annulus r_min..r_max."""
    r = math.hypot(x, y)
    if r < 1e-6:
        return g.r_min, 0.0
    rc = min(max(r, g.r_min), g.r_max)
    return x * rc / r, y * rc / r


def ik(g: ScaraGeometry, x: float, y: float) -> tuple[float, float] | None:
    """Joint angles for pusher at (x, y) with the configured elbow side, or None
    if out of reach / outside joint limits. Caller should clamp_xy() first."""
    r2 = x * x + y * y
    c2 = (r2 - g.l1 ** 2 - g.l2 ** 2) / (2.0 * g.l1 * g.l2)
    if c2 < -1.0 or c2 > 1.0:
        return None
    q2 = g.elbow_sign * math.acos(c2)
    q1 = math.atan2(y, x) - math.atan2(g.l2 * math.sin(q2), g.l1 + g.l2 * math.cos(q2))
    q1 = math.atan2(math.sin(q1), math.cos(q1))          # wrap to (-pi, pi]
    if not (g.q1_min <= q1 <= g.q1_max) or abs(q2) > g.q2_limit:
        return None
    return q1, q2


def safe_target(g: ScaraGeometry, x: float, y: float,
                prev: tuple[float, float]) -> tuple[float, float, float, float]:
    """Clamp a desired pusher target to something reachable. If the clamped point
    still violates a joint limit, hold the previous (known-good) target.
    Returns (x, y, q1, q2)."""
    x, y = clamp_xy(g, x, y)
    q = ik(g, x, y)
    if q is None:
        # Joint limit in the way. Go as far toward the goal as is still reachable, along the
        # straight line from the previous target, so the pusher slides up to the limit
        # instead of freezing there (a policy run sat 100 s at the -92 deg shoulder limit,
        # 2026-12-01). Bisection; the previous target is reachable by construction.
        px, py = prev
        if ik(g, px, py) is None:
            raise ValueError("previous target is not reachable either")
        lo, hi = 0.0, 1.0
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if ik(g, px + mid * (x - px), py + mid * (y - py)) is None:
                hi = mid
            else:
                lo = mid
        x, y = px + lo * (x - px), py + lo * (y - py)
        q = ik(g, x, y)
    return x, y, q[0], q[1]


COUNTS_PER_REV = 4096
CENTER = 2048   # calibration writes Homing_Offset so the zero pose reads 2048


def counts_to_angle(present: int, sign: int) -> float:
    """Present_Position (0..4095, zero pose = 2048) -> joint angle (rad)."""
    return sign * (present - CENTER) * 2.0 * math.pi / COUNTS_PER_REV


def angle_to_counts(q: float, sign: int) -> int:
    """Joint angle (rad) -> Goal_Position. |q| < pi keeps it inside 0..4095,
    so a goal never crosses the encoder seam (no long-way-round moves)."""
    c = CENTER + sign * q * COUNTS_PER_REV / (2.0 * math.pi)
    return int(round(min(max(c, 0), COUNTS_PER_REV - 1)))
