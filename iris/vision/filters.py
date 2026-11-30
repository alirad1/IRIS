"""Smoothing for the tracked hand point."""
from __future__ import annotations

import math
from typing import Optional, Sequence, Tuple


class OneEuro:
    """One-euro filter (Casiez et al. 2012) on a 2D point. Strong smoothing when
    still, less lag when moving fast."""

    def __init__(self, min_cutoff: float = 0.4, beta: float = 0.005, d_cutoff: float = 1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.reset()

    def reset(self) -> None:
        self.x: Optional[Tuple[float, float]] = None
        self.dx = (0.0, 0.0)
        self.t: Optional[float] = None

    @staticmethod
    def _alpha(cutoff: float, dt: float) -> float:
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, p: Sequence[float], t: float) -> Tuple[float, float]:
        p = (float(p[0]), float(p[1]))
        if self.x is None or self.t is None or t <= self.t:
            self.x, self.t = p, t
            return p
        dt = t - self.t
        self.t = t
        raw_dx = ((p[0] - self.x[0]) / dt, (p[1] - self.x[1]) / dt)
        ad = self._alpha(self.d_cutoff, dt)
        self.dx = (self.dx[0] + ad * (raw_dx[0] - self.dx[0]),
                   self.dx[1] + ad * (raw_dx[1] - self.dx[1]))
        speed = math.hypot(*self.dx)
        a = self._alpha(self.min_cutoff + self.beta * speed, dt)
        self.x = (self.x[0] + a * (p[0] - self.x[0]), self.x[1] + a * (p[1] - self.x[1]))
        return self.x
