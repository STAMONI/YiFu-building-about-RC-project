"""Pure-algorithm 2D Constant-Velocity Kalman Filter + ring-buffer t0 backtracking.

Zero rclpy dependency so students can run and tune tracking/handover math on Windows or Orin.
"""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Optional, Tuple

import numpy as np


class CVKalman2D:
    """2D Constant-Velocity Kalman Filter for [x, y, vx, vy]."""

    def __init__(self, x: float, y: float, q_accel: float = 0.8, r_meas: float = 0.08) -> None:
        self.x = np.array([float(x), float(y), 0.0, 0.0], dtype=np.float64)
        self.P = np.diag([0.2, 0.2, 1.0, 1.0]).astype(np.float64)
        self.q_accel = float(q_accel)
        self.R = np.diag([r_meas, r_meas]).astype(np.float64)
        self.H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        self.I4 = np.eye(4, dtype=np.float64)

    def predict(self, dt: float) -> Tuple[float, float]:
        dt = max(1e-4, min(1.0, float(dt)))
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        q = self.q_accel
        Q = q * np.array(
            [
                [0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
                [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
                [0.5 * dt3, 0.0, dt2, 0.0],
                [0.0, 0.5 * dt3, 0.0, dt2],
            ],
            dtype=np.float64,
        )
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1])

    def update(self, mx: float, my: float) -> Tuple[float, float]:
        z = np.array([float(mx), float(my)], dtype=np.float64)
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + (K @ y)
        self.P = (self.I4 - K @ self.H) @ self.P
        return float(self.x[0]), float(self.x[1])


class TrajectoryRingBuffer:
    """Time-indexed ring buffer (up to max_horizon_s) for t0 historical lookup."""

    def __init__(self, max_horizon_s: float = 10.0, maxlen: int = 400) -> None:
        self.max_horizon_s = float(max_horizon_s)
        self._buf: Deque[Tuple[float, float, float]] = deque(maxlen=maxlen)

    def append(self, ts: float, x: float, y: float) -> None:
        self._buf.append((float(ts), float(x), float(y)))
        cutoff = float(ts) - self.max_horizon_s
        while self._buf and self._buf[0][0] < cutoff:
            self._buf.popleft()

    def lookup_at(self, t0: float, max_dt_s: float = 0.25) -> Optional[Tuple[float, float]]:
        """Return interpolated or nearest (x, y) at historical timestamp t0."""
        if not self._buf:
            return None
        best_pos: Optional[Tuple[float, float]] = None
        best_dt = float("inf")
        for ts, x, y in self._buf:
            dt = abs(ts - t0)
            if dt < best_dt:
                best_dt = dt
                best_pos = (x, y)
        return best_pos if best_dt <= max_dt_s else None


def euclidean_dist(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])
