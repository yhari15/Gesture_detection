"""
frenet_planner.py  –  Pure Python (no ROS), importable from ROS1 or ROS2
─────────────────────────────────────────────────────────────────────────
Sampling-based trajectory planner in Frenet coordinates.

Reference: Werling et al., "Optimal Trajectory Generation for Dynamic
Street Scenarios in a Frenet Frame", ICRA 2010.

Coordinate convention
~~~~~~~~~~~~~~~~~~~~~
  s  : arc-length progress along reference path  [m]
  d  : signed lateral deviation (+left / −right) [m]
  t  : time                                       [s]
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


# ── data structures ────────────────────────────────────────────────────────────

@dataclass
class FrenetState:
    s: float = 0.0
    s_d: float = 0.0
    s_dd: float = 0.0
    d: float = 0.0
    d_d: float = 0.0
    d_dd: float = 0.0


@dataclass
class FrenetTrajectory:
    t:   List[float] = field(default_factory=list)
    s:   List[float] = field(default_factory=list)
    s_d: List[float] = field(default_factory=list)
    s_dd:List[float] = field(default_factory=list)
    d:   List[float] = field(default_factory=list)
    d_d: List[float] = field(default_factory=list)
    d_dd:List[float] = field(default_factory=list)
    x:   List[float] = field(default_factory=list)
    y:   List[float] = field(default_factory=list)
    yaw: List[float] = field(default_factory=list)
    curv:List[float] = field(default_factory=list)
    cost: float = float("inf")


# ── polynomial helpers ─────────────────────────────────────────────────────────

class _QuinticPoly:
    """Quintic polynomial satisfying position/velocity/acceleration BCs at t=0 and t=T."""

    def __init__(self, x0, v0, a0, x1, v1, a1, T: float):
        self.a0 = x0
        self.a1 = v0
        self.a2 = a0 / 2.0
        A = np.array([
            [T**3,   T**4,    T**5],
            [3*T**2, 4*T**3,  5*T**4],
            [6*T,   12*T**2, 20*T**3],
        ])
        b = np.array([
            x1 - self.a0 - self.a1*T - self.a2*T**2,
            v1 - self.a1 - 2*self.a2*T,
            a1 - 2*self.a2,
        ])
        self.a3, self.a4, self.a5 = np.linalg.solve(A, b)

    def x(self, t):
        return (self.a0 + self.a1*t + self.a2*t**2 +
                self.a3*t**3 + self.a4*t**4 + self.a5*t**5)

    def dx(self, t):
        return (self.a1 + 2*self.a2*t + 3*self.a3*t**2 +
                4*self.a4*t**3 + 5*self.a5*t**4)

    def ddx(self, t):
        return (2*self.a2 + 6*self.a3*t +
                12*self.a4*t**2 + 20*self.a5*t**3)

    def dddx(self, t):
        return 6*self.a3 + 24*self.a4*t + 60*self.a5*t**2


class _CubicPoly:
    """Cubic polynomial satisfying position/velocity BCs at t=0 and t=T."""

    def __init__(self, x0, v0, x1, v1, T: float):
        self.a0 = x0
        self.a1 = v0
        A = np.array([[T**2, T**3], [2*T, 3*T**2]])
        b = np.array([x1 - x0 - v0*T, v1 - v0])
        self.a2, self.a3 = np.linalg.solve(A, b)

    def x(self, t):
        return self.a0 + self.a1*t + self.a2*t**2 + self.a3*t**3

    def dx(self, t):
        return self.a1 + 2*self.a2*t + 3*self.a3*t**2

    def ddx(self, t):
        return 2*self.a2 + 6*self.a3*t


# ── reference path ─────────────────────────────────────────────────────────────

class ReferencePath:
    """Pre-computed spline-like quantities along a waypoint list."""

    def __init__(self, wx: List[float], wy: List[float]):
        wx = np.array(wx, dtype=float)
        wy = np.array(wy, dtype=float)
        ds = np.hypot(np.diff(wx), np.diff(wy))
        self.s    = np.concatenate([[0.0], np.cumsum(ds)])
        self.x    = wx
        self.y    = wy
        dxds = np.gradient(wx, self.s)
        dyds = np.gradient(wy, self.s)
        self.yaw  = np.arctan2(dyds, dxds)
        ddxds = np.gradient(dxds, self.s)
        ddyds = np.gradient(dyds, self.s)
        denom = np.maximum(1e-9, (dxds**2 + dyds**2)**1.5)
        self.curv = (dxds * ddyds - dyds * ddxds) / denom
        self.length = float(self.s[-1])

    def nearest_index(self, px: float, py: float) -> int:
        d2 = (self.x - px)**2 + (self.y - py)**2
        return int(np.argmin(d2))

    def cartesian_to_frenet(self, px, py, vyaw, vspeed, ax=0.0, ay=0.0) -> Tuple[FrenetState, int]:
        idx = self.nearest_index(px, py)
        dx  = px - self.x[idx]
        dy  = py - self.y[idx]
        phi = self.yaw[idx]

        s   = float(self.s[idx])
        d   = float(-dx * np.sin(phi) + dy * np.cos(phi))

        yaw_err = vyaw - phi
        s_d  = float(vspeed * np.cos(yaw_err))
        d_d  = float(vspeed * np.sin(yaw_err))

        a    = float(np.hypot(ax, ay))
        s_dd = float(a * np.cos(yaw_err))
        d_dd = float(a * np.sin(yaw_err))

        return FrenetState(s=s, s_d=s_d, s_dd=s_dd, d=d, d_d=d_d, d_dd=d_dd), idx

    def frenet_to_cartesian(self, s: float, d: float) -> Tuple[float, float, float]:
        # Wrap s to path length for looping tracks
        s = s % self.length
        idx = int(np.searchsorted(self.s, s, side="right")) - 1
        idx = max(0, min(idx, len(self.s) - 1))
        phi = float(self.yaw[idx])
        x   = float(self.x[idx]) + d * float(-np.sin(phi))
        y   = float(self.y[idx]) + d * float(np.cos(phi))
        return x, y, phi


# ── planner ────────────────────────────────────────────────────────────────────

class FrenetPlanner:
    """
    Sampling-based trajectory planner.

    Parameters can be overridden at construction time.
    """

    def __init__(
        self,
        ref_path: ReferencePath,
        dt: float       = 0.1,
        T_min: float    = 2.0,
        T_max: float    = 4.0,
        T_step: float   = 0.5,
        d_samples: int  = 5,
        max_d: float    = 2.0,
        ds_speed: float = 0.5,
        n_speed: int    = 3,
        max_speed: float = 4.0,
        max_accel: float = 2.0,
        max_curv: float  = 0.8,
        k_jerk:  float  = 0.1,
        k_time:  float  = 0.1,
        k_d:     float  = 1.0,
        k_speed: float  = 0.5,
    ):
        self.ref  = ref_path
        self.dt   = dt
        self.T_min, self.T_max, self.T_step = T_min, T_max, T_step
        self.d_samples, self.max_d = d_samples, max_d
        self.ds_speed, self.n_speed = ds_speed, n_speed
        self.max_speed, self.max_accel, self.max_curv = max_speed, max_accel, max_curv
        self.k_jerk, self.k_time, self.k_d, self.k_speed = k_jerk, k_time, k_d, k_speed

    def plan(self, state: FrenetState, target_speed: float) -> Optional[FrenetTrajectory]:
        """Return the lowest-cost feasible trajectory, or None."""
        candidates: List[FrenetTrajectory] = []

        d_targets = np.linspace(-self.max_d, self.max_d, self.d_samples)
        T_range   = np.arange(self.T_min, self.T_max + 1e-9, self.T_step)
        sv_range  = np.linspace(
            max(0.0, target_speed - self.ds_speed),
            target_speed + self.ds_speed,
            self.n_speed
        )

        for di in d_targets:
            for Ti in T_range:
                lat = _QuinticPoly(state.d, state.d_d, state.d_dd,
                                   di, 0.0, 0.0, Ti)
                for sv in sv_range:
                    s_end = state.s + state.s_d * Ti
                    lon   = _CubicPoly(state.s, state.s_d, s_end, sv, Ti)
                    traj  = self._build(lat, lon, Ti)
                    if traj is not None:
                        traj.cost = self._cost(traj, di, target_speed, Ti)
                        candidates.append(traj)

        return min(candidates, key=lambda t: t.cost, default=None)

    def _build(self, lat: _QuinticPoly, lon: _CubicPoly, T: float) -> Optional[FrenetTrajectory]:
        ts = np.arange(0.0, T + 1e-9, self.dt)
        traj = FrenetTrajectory()
        for t in ts:
            s    = lon.x(t);   sd  = lon.dx(t); sdd = lon.ddx(t)
            d    = lat.x(t);   dd  = lat.dx(t); ddd = lat.ddx(t)
            if abs(sd) > self.max_speed or abs(sdd) > self.max_accel:
                return None
            x, y, yaw = self.ref.frenet_to_cartesian(s, d)
            traj.t.append(t);   traj.s.append(s);   traj.s_d.append(sd)
            traj.s_dd.append(sdd); traj.d.append(d); traj.d_d.append(dd)
            traj.d_dd.append(ddd); traj.x.append(x); traj.y.append(y)
            traj.yaw.append(yaw)
        return traj if traj.t else None

    def _cost(self, traj: FrenetTrajectory, d_target: float,
              target_speed: float, T: float) -> float:
        jerk_lat = sum(v**2 for v in traj.d_dd)
        jerk_lon = sum(v**2 for v in traj.s_dd)
        lat_dev  = sum(d**2 for d in traj.d)
        speed_e  = (traj.s_d[-1] - target_speed)**2 if traj.s_d else 0.0
        return (self.k_jerk * (jerk_lat + jerk_lon) +
                self.k_time * T +
                self.k_d    * lat_dev +
                self.k_speed * speed_e)


# ── pure-pursuit controller ────────────────────────────────────────────────────

def pure_pursuit(
    cur_x: float, cur_y: float, cur_yaw: float,
    wx: List[float], wy: List[float],
    speed: float,
    lookahead: float,
    wheelbase: float,
) -> Tuple[float, float]:
    """
    Pure-pursuit lateral controller.

    Returns
    -------
    steer_angle : float  (rad, positive = left)
    target_speed : float (m/s, passed through unchanged)
    """
    # Find the lookahead point
    lx, ly = None, None
    for i in range(len(wx)):
        dx = wx[i] - cur_x
        dy = wy[i] - cur_y
        dist = np.hypot(dx, dy)
        if dist >= lookahead:
            lx, ly = wx[i], wy[i]
            break

    if lx is None:
        # Fallback: track last waypoint
        lx, ly = float(wx[-1]), float(wy[-1])

    # Transform lookahead point to vehicle frame
    alpha = np.arctan2(ly - cur_y, lx - cur_x) - cur_yaw
    steer = np.arctan2(2.0 * wheelbase * np.sin(alpha), lookahead)
    steer = float(np.clip(steer, -0.5, 0.5))
    return steer, float(speed)


# ── waypoint utilities ─────────────────────────────────────────────────────────

def load_cartesian_waypoints(csv_path: str) -> Tuple[List[float], List[float]]:
    """Load x,y waypoints from a CSV with columns: x, y  (no header)."""
    import csv as _csv
    xs, ys = [], []
    with open(csv_path) as f:
        for row in _csv.reader(f):
            if len(row) >= 2:
                try:
                    xs.append(float(row[0]))
                    ys.append(float(row[1]))
                except ValueError:
                    pass
    return xs, ys


def generate_oval_waypoints(
    cx: float = -17.0, cy: float = -18.0,
    rx: float = 18.0,  ry: float = 8.0,
    n:  int   = 200,
) -> Tuple[List[float], List[float]]:
    """Generate a closed oval loop for simulator testing."""
    theta = np.linspace(0, 2 * np.pi, n, endpoint=False)
    xs = (cx + rx * np.cos(theta)).tolist()
    ys = (cy + ry * np.sin(theta)).tolist()
    return xs, ys
