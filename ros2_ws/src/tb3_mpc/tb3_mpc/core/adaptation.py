"""Online wheel-scale identification (recursive least squares).

The plant's true body twist, with right/left wheel scale factors (s_r, s_l), is

    v_eff = (s_r v_R + s_l v_L) / 2,      w_eff = (s_r v_R - s_l v_L) / L,
    v_R = v + (L/2) w,   v_L = v - (L/2) w      (commanded rim speeds).

Over a window of W control periods the measured pose change is *linear* in
(s_r, s_l) once the (measured) headings along the window are fixed:

    dx         = sum_j dt (s_r v_R,j + s_l v_L,j)/2 cos(th_j + w_j dt/2)
    dy         = sum_j dt (s_r v_R,j + s_l v_L,j)/2 sin(th_j + w_j dt/2)
    (L/2) dth  = sum_j dt (s_r v_R,j - s_l v_L,j)/2

so each control period contributes three scalar regressions, solved by
exponentially-forgetting RLS. A window (rather than one-step differences)
averages pose-measurement noise; estimates are clipped to [1 - b, 1 + b].

Observability caveat: in simulation the controller is fed the *true* pose. On
the real robot, encoder odometry integrates the same wrong wheel radius, so
only the IMU-fused heading carries information about the bias.
"""
from __future__ import annotations

from collections import deque

import numpy as np

from .model import BURGER, RobotLimits, wrap_angle


class WheelScaleEstimator:
    def __init__(self, dt: float, window: int = 5, forgetting: float = 0.99, bound: float = 0.3,
                 p0: float = 0.01, min_excitation: float = 1e-4, lim: RobotLimits = BURGER):
        self.dt, self.W, self.lam, self.bound = dt, int(window), float(forgetting), float(bound)
        self.p0, self.min_exc, self.a = p0, min_excitation, lim.half_track
        self.reset()

    def reset(self) -> None:
        self.theta = np.ones(2)                    # (s_r, s_l)
        self.P = np.eye(2) * self.p0
        self._x = deque(maxlen=self.W + 1)         # measured poses
        self._u = deque(maxlen=self.W)             # inputs applied between consecutive poses
        self.n_updates = 0

    def push_input(self, u) -> None:
        """Input applied from the latest measured pose until the next one."""
        self._u.append(np.asarray(u, float).copy())

    def update(self, x_meas) -> np.ndarray:
        """Add a measured pose; returns the current (s_r, s_l) estimate."""
        self._x.append(np.asarray(x_meas, float).copy())
        if len(self._x) < self.W + 1 or len(self._u) < self.W:
            return self.theta
        xs, us = list(self._x), list(self._u)[-self.W:]
        a, dt = self.a, self.dt
        rows, ys = [], []
        cx = cy = 0.0
        phi_px, phi_py, phi_th = np.zeros(2), np.zeros(2), np.zeros(2)
        for j, u in enumerate(us):
            vr, vl = u[0] + a * u[1], u[0] - a * u[1]
            th = xs[j][2] + 0.5 * u[1] * dt
            c, s = np.cos(th), np.sin(th)
            phi_px += 0.5 * dt * np.array([vr * c, vl * c])
            phi_py += 0.5 * dt * np.array([vr * s, vl * s])
            phi_th += 0.5 * dt * np.array([vr, -vl])
        d = xs[-1] - xs[0]
        rows = [phi_px, phi_py, phi_th]
        ys = [d[0], d[1], a * wrap_angle(d[2])]
        if sum(float(r @ r) for r in rows) < self.min_exc:
            return self.theta                      # standing still: nothing to learn
        self.P /= self.lam
        for phi, y in zip(rows, ys):
            Pphi = self.P @ phi
            k = Pphi / (1.0 + phi @ Pphi)
            self.theta = self.theta + k * (y - phi @ self.theta)
            self.P = self.P - np.outer(k, Pphi)
        self.theta = np.clip(self.theta, 1 - self.bound, 1 + self.bound)
        self.n_updates += 1
        return self.theta


def input_map(s_r: float, s_l: float, lim: RobotLimits = BURGER) -> np.ndarray:
    """2x2 matrix M with (v_eff, w_eff) = M (v, w) for wheel scales (s_r, s_l)."""
    a, L = lim.half_track, lim.wheel_separation
    return np.array([[(s_r + s_l) / 2, a * (s_r - s_l) / 2],
                     [(s_r - s_l) / L, a * (s_r + s_l) / L]])
