"""Model predictive contouring control (path following) for the unicycle.

Trajectory tracking chases a point that moves with time; after a detour around an
obstacle that point has moved on and the robot cuts a chord to catch up. MPCC
follows the *path* instead: the path coordinate s becomes a state with its own
speed input v_s >= 0, and the cost penalises the contouring error e_c (distance
across the path) and the lag error e_l (along it) at the point p(s), minus a
progress reward:

    min  sum_k  q_c e_c^2 + q_l e_l^2 + q_th 2(1 - cos(th - th_p)) - q_p v_s
                + ||u_k - u_{k-1}||^2_S + r_w w^2           (+ terminal, + rho * slack)
    s.t. x_{k+1} = F_RK4(x_k, (v, w)),  s_{k+1} = s_k + v_s dt,  s <= L
         wheel diamond, box and rate limits on (v, w),  0 <= v_s <= v_ref(s_k)
         the same discrete-time CBF obstacle constraints as the tracking NMPC.

The progress speed is capped by the reference's own speed profile, so MPCC is not
allowed to win by driving faster than the time-parameterised reference. The path
near the robot is fitted each step with degree-4 polynomials x(sigma), y(sigma)
over a window ahead of the projection s_0; the coefficients are NLP parameters,
so the problem is built once.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import casadi as ca
import numpy as np

from .model import BURGER, RobotLimits
from .nmpc import DUMMY_OBSTACLE
from .references import Reference

DEG = 4


@dataclass
class MPCCConfig:
    N: int = 20
    dt: float = 0.1
    q_c: float = 30.0
    q_l: float = 30.0
    q_th: float = 0.5
    q_p: float = 3.0
    r_w: float = 0.05
    s_v: float = 0.3
    s_w: float = 0.1
    s_vs: float = 0.3
    terminal_factor: float = 5.0
    window: float = 1.2                 # m of path fitted ahead of s_0
    vs_floor: float = 0.02              # m/s minimum progress-speed cap
    obstacle_mode: str = "cbf"          # 'none' | 'cbf'
    max_obstacles: int = 8
    gamma: float = 0.2
    lookahead: float = 0.05
    slack_weight: float = 1e4
    limits: RobotLimits = field(default_factory=lambda: BURGER)
    max_iter: int = 100
    tol: float = 1e-4
    max_wall_time: float = 0.08
    max_consecutive_failures: int = 3


def _polyval(c, s):
    out = c[DEG]
    for i in range(DEG - 1, -1, -1):
        out = out * s + c[i]
    return out


def _polyder(c, s):
    out = DEG * c[DEG]
    for i in range(DEG - 1, 0, -1):
        out = out * s + i * c[i]
    return out


class MPCC:
    name = "mpcc"

    def __init__(self, cfg: MPCCConfig | None = None):
        self.cfg = cfg or MPCCConfig()
        self.dt = self.cfg.dt
        self._build()
        self.reset()

    # ------------------------------------------------------------------ build
    def _build(self) -> None:
        c, lim = self.cfg, self.cfg.limits
        N, M = c.N, c.max_obstacles
        cbf = c.obstacle_mode == "cbf"
        xs, us = ca.SX.sym("x", 3), ca.SX.sym("u", 2)
        f = ca.Function("f", [xs, us], [ca.vertcat(us[0] * ca.cos(xs[2]), us[0] * ca.sin(xs[2]), us[1])])
        k1 = f(xs, us); k2 = f(xs + c.dt / 2 * k1, us); k3 = f(xs + c.dt / 2 * k2, us); k4 = f(xs + c.dt * k3, us)
        F = ca.Function("F", [xs, us], [xs + c.dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)])

        X = ca.SX.sym("X", 4, N + 1)            # x, y, th, s
        U = ca.SX.sym("U", 3, N)                # v, w, v_s
        S = ca.SX.sym("S", M, N) if cbf else ca.SX.zeros(0, 0)
        x0 = ca.SX.sym("x0", 4)
        CX, CY = ca.SX.sym("cx", DEG + 1), ca.SX.sym("cy", DEG + 1)
        sfit = ca.SX.sym("sfit")
        vcap = ca.SX.sym("vcap", N)
        u_prev = ca.SX.sym("u_prev", 3)
        OBS = ca.SX.sym("obs", 3, M)

        def errors(xk):
            sig = xk[3] - sfit
            xr, yr = _polyval(CX, sig), _polyval(CY, sig)
            dx, dy = _polyder(CX, sig), _polyder(CY, sig)
            nrm = ca.sqrt(dx ** 2 + dy ** 2 + 1e-9)
            tx, ty = dx / nrm, dy / nrm
            ex, ey = xk[0] - xr, xk[1] - yr
            ec = -ty * ex + tx * ey
            el = tx * ex + ty * ey
            eth = 1 - (ca.cos(xk[2]) * tx + ca.sin(xk[2]) * ty)
            return ec, el, eth

        def h(xk, j):
            px = xk[0] + c.lookahead * ca.cos(xk[2])
            py = xk[1] + c.lookahead * ca.sin(xk[2])
            return (px - OBS[0, j]) ** 2 + (py - OBS[1, j]) ** 2 - OBS[2, j] ** 2

        Sw = ca.diag(ca.DM([c.s_v, c.s_w, c.s_vs]))
        J = 0
        g, lbg, ubg = [X[:, 0] - x0], [0] * 4, [0] * 4
        a = lim.half_track
        du_max = np.array([lim.a_max, lim.alpha_max]) * c.dt
        for k in range(N):
            ec, el, eth = errors(X[:, k])
            J += c.q_c * ec ** 2 + c.q_l * el ** 2 + 2 * c.q_th * eth - c.q_p * U[2, k] + c.r_w * U[1, k] ** 2
            du = U[:, k] - (u_prev if k == 0 else U[:, k - 1])
            J += ca.mtimes([du.T, Sw, du])
            xn = F(X[:3, k], U[:2, k])
            g.append(X[:3, k + 1] - xn); lbg += [0] * 3; ubg += [0] * 3
            g.append(X[3, k + 1] - X[3, k] - c.dt * U[2, k]); lbg.append(0); ubg.append(0)
            for sv in (1, -1):
                for sw in (1, -1):
                    g.append(sv * U[0, k] + sw * a * U[1, k]); lbg.append(-ca.inf); ubg.append(lim.wheel_speed_max)
            g.append(du[:2]); lbg += list(-du_max); ubg += list(du_max)
            g.append(U[2, k] - vcap[k]); lbg.append(-ca.inf); ubg.append(0)
            if cbf:
                for j in range(M):
                    g.append(h(X[:3, k + 1], j) - (1 - c.gamma) * h(X[:3, k], j) + S[j, k])
                    lbg.append(0); ubg.append(ca.inf)
        ec, el, eth = errors(X[:, N])
        J += c.terminal_factor * (c.q_c * ec ** 2 + c.q_l * el ** 2 + 2 * c.q_th * eth)
        if cbf:
            J += c.slack_weight * ca.sum1(ca.vec(S))

        w = ca.vertcat(ca.vec(X), ca.vec(U), ca.vec(S) if cbf else ca.SX.zeros(0, 1))
        p = ca.vertcat(x0, CX, CY, sfit, vcap, u_prev, ca.vec(OBS))
        self.solver = ca.nlpsol("mpcc", "ipopt", {"x": w, "f": J, "g": ca.vertcat(*g), "p": p}, {
            "ipopt.max_iter": c.max_iter, "ipopt.tol": c.tol, "ipopt.acceptable_tol": 10 * c.tol,
            "ipopt.acceptable_iter": 5, "ipopt.print_level": 0, "ipopt.sb": "yes",
            "ipopt.max_wall_time": c.max_wall_time, "ipopt.warm_start_init_point": "yes",
            "ipopt.mu_init": 1e-3, "print_time": False})
        nX, nU, nS = 4 * (N + 1), 3 * N, (M * N if cbf else 0)
        self._nX, self._nU, self._nS = nX, nU, nS
        self._lbw, self._ubw = np.full(nX + nU + nS, -np.inf), np.full(nX + nU + nS, np.inf)
        self._lbw[nX:nX + nU:3], self._ubw[nX:nX + nU:3] = lim.v_min, lim.v_max
        self._lbw[nX + 1:nX + nU:3], self._ubw[nX + 1:nX + nU:3] = -lim.w_max, lim.w_max
        self._lbw[nX + 2:nX + nU:3] = 0.0
        self._lbw[nX + nU:] = 0.0
        self._lbg, self._ubg = np.array(lbg, float), np.array(ubg, float)

    # ------------------------------------------------------------------ path helpers
    def _set_path(self, ref: Reference) -> None:
        seg = np.hypot(np.diff(ref.x), np.diff(ref.y))
        keep = np.r_[True, seg > 1e-6]                 # drop repeated samples (rest phases)
        x, y, v = ref.x[keep], ref.y[keep], ref.v[keep]
        s = np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
        self._path = (s, x, y, np.abs(v))
        self._L = float(s[-1])
        self._ref_id = id(ref)

    def _project(self, p, s_prev) -> float:
        s, x, y, _ = self._path
        lo, hi = (0.0, 1.0) if s_prev is None else (s_prev - 0.3, s_prev + 1.0)
        m = (s >= lo) & (s <= hi)
        i = np.argmin(np.where(m, np.hypot(x - p[0], y - p[1]), np.inf))
        return float(s[i])

    def _fit(self, s0: float):
        s, x, y, _ = self._path
        a = min(max(s0 - 0.1, 0.0), max(self._L - self.cfg.window, 0.0))
        b = min(a + self.cfg.window, self._L)
        m = (s >= a) & (s <= b)
        if m.sum() < DEG + 2:
            m = np.argsort(np.abs(s - s0))[: DEG + 6]
        sig = s[m] - a
        cx = np.polynomial.polynomial.polyfit(sig, x[m], DEG)
        cy = np.polynomial.polynomial.polyfit(sig, y[m], DEG)
        return cx, cy, a

    def _vcap(self, s0: float) -> np.ndarray:
        s, _, _, v = self._path
        c = self.cfg
        caps, sk = [], s0
        for _ in range(c.N):
            vk = max(float(np.interp(sk, s, v)), c.vs_floor)
            caps.append(vk)
            sk = min(sk + vk * c.dt, self._L)
        return np.array(caps)

    # ------------------------------------------------------------------ solve
    def reset(self) -> None:
        self._w0 = self._lam_g0 = self._lam_x0 = None
        self._u_prev = np.zeros(3)
        self._s = None
        self._ref_id = None
        self._plan_U = None
        self._fails = 0

    def set_applied_input(self, u) -> None:
        self._u_prev[:2] = np.asarray(u, float)

    def compute(self, t: float, x: np.ndarray, ref: Reference, obstacles=None):
        c = self.cfg
        N = c.N
        if self._ref_id != id(ref):
            self._set_path(ref)
            self._s = None
        x = np.asarray(x, float)
        s0 = self._project(x[:2], self._s)
        if self._s is not None:
            s0 = max(s0, self._s - 0.05)                 # progress does not run backwards
        self._s = s0
        cx, cy, sfit = self._fit(s0)
        vcap = self._vcap(s0)
        obs = np.tile(np.array(DUMMY_OBSTACLE, float)[:, None], (1, c.max_obstacles))
        if obstacles is not None and len(obstacles):
            o = np.asarray(obstacles, float)
            o = (o.reshape(-1, 3) if o.ndim == 1 else o)[: c.max_obstacles, :3]
            obs[:, : len(o)] = o.T
        x0 = np.r_[x, s0]
        p = np.concatenate([x0, cx, cy, [sfit], vcap, self._u_prev, obs.T.ravel()])
        lbw, ubw = self._lbw.copy(), self._ubw.copy()
        lbw[3:self._nX:4], ubw[3:self._nX:4] = s0 - 1e-6, self._L
        w0 = self._guess(x0, vcap)
        args = dict(x0=w0, p=p, lbx=lbw, ubx=ubw, lbg=self._lbg, ubg=self._ubg)
        if self._lam_g0 is not None:
            args.update(lam_g0=self._lam_g0, lam_x0=self._lam_x0)
        tic = time.perf_counter()
        sol = self.solver(**args)
        solve_time = time.perf_counter() - tic
        st = self.solver.stats()
        status = st.get("return_status", "unknown")
        ok = st.get("success", False) or status in ("Solve_Succeeded", "Solved_To_Acceptable_Level")
        w = np.asarray(sol["x"]).ravel()
        X = w[: self._nX].reshape(N + 1, 4).T
        U = w[self._nX: self._nX + self._nU].reshape(N, 3).T
        slack = w[self._nX + self._nU:]
        if ok:
            self._fails = 0
            self._w0, self._plan_U = w, U
            self._lam_g0, self._lam_x0 = np.asarray(sol["lam_g"]).ravel(), np.asarray(sol["lam_x"]).ravel()
            u3, fallback = U[:, 0].copy(), "none"
        else:
            self._fails += 1
            self._lam_g0 = self._lam_x0 = None
            if self._plan_U is not None and self._fails <= c.max_consecutive_failures and self._plan_U.shape[1] > 1:
                self._plan_U = self._plan_U[:, 1:]
                u3, fallback = self._plan_U[:, 0].copy(), "previous_plan"
            else:
                self._w0 = None
                u3, fallback = np.zeros(3), "brake"
        self._u_prev = u3.copy()
        info = {"solve_time": solve_time, "status": status, "success": bool(ok), "fallback": fallback,
                "pred_X": X[:3], "pred_U": U[:2], "s": s0, "path_length": self._L,
                "max_slack": float(slack.max()) if slack.size else 0.0}
        return u3[:2], info

    def _guess(self, x0, vcap) -> np.ndarray:
        N = self.cfg.N
        if self._w0 is None:
            X = np.tile(x0[:, None], (1, N + 1))
            X[3] = np.minimum(x0[3] + np.r_[0, np.cumsum(vcap)] * self.cfg.dt, self._L)
            U = np.zeros((3, N))
            U[2] = vcap
            return np.concatenate([X.T.ravel(), U.T.ravel(), np.zeros(self._nS)])
        w = self._w0
        X = w[: self._nX].reshape(N + 1, 4).T
        U = w[self._nX: self._nX + self._nU].reshape(N, 3).T
        S = w[self._nX + self._nU:]
        X = np.hstack([X[:, 1:], X[:, -1:]]); U = np.hstack([U[:, 1:], U[:, -1:]])
        X[2] += 2 * np.pi * np.round((x0[2] - X[2, 0]) / (2 * np.pi))
        X[:, 0] = x0
        X[3] = np.clip(X[3], x0[3], self._L)
        if self._nS:
            S = S.reshape(N, -1).T
            S = np.hstack([S[:, 1:], S[:, -1:]]).T.ravel()
        return np.concatenate([X.T.ravel(), U.T.ravel(), S])
