#!/usr/bin/env python3
"""Tune MPCC weights (q_c, q_l, q_p) with the same 24-point budget the other controllers got.

Held-out seeds 100-103 of the obstacle scenarios (random_spline + point_to_point, two
LiDAR-perceived obstacles, t_extra = 10 s). Objective: failures first (no collision and
final error < 0.15 m), then mean geometric path error. Writes results/tuned_mpcc.json.
"""
from __future__ import annotations

import itertools
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "tb3_mpc"))
from tb3_mpc.core import make_controller  # noqa: E402
from tb3_mpc.core.scenarios import make_scenario  # noqa: E402
from tb3_mpc.core.simulator import EpisodeConfig, run_episode  # noqa: E402

SEEDS = range(100, 104)
GRID = list(itertools.product([3.0, 10.0, 30.0], [10.0, 30.0], [3.0, 10.0, 30.0, 100.0]))


def path_error(x, ref) -> np.ndarray:
    P = np.column_stack([ref.x[::5], ref.y[::5]])
    return np.min(np.hypot(x[:, None, 0] - P[None, :, 0], x[:, None, 1] - P[None, :, 1]), axis=1)


def evaluate(arg):
    qc, ql, qp = arg
    c = make_controller("mpcc", {"q_c": qc, "q_l": ql, "q_p": qp, "max_wall_time": 1.0})
    fails, pe = 0, []
    for fam in ["random_spline", "point_to_point"]:
        for s in SEEDS:
            sc = make_scenario(fam, s, n_obstacles=2)
            log = run_episode(c, sc["ref"], sc["x0"], obstacles=sc["obstacles"],
                              ep=EpisodeConfig(perceive_with_lidar=True, t_extra=10.0), seed=s)
            fin = float(np.hypot(*(log["x_final"][:2] - sc["ref"].end_pose[:2])))
            fails += int(log["collided"] or fin >= 0.15)
            pe.append(float(path_error(log["x"][:, :2], sc["ref"])[log["t"] >= 5.0].mean()))
    return qc, ql, qp, fails, float(np.mean(pe))


def main():
    with ProcessPoolExecutor(12) as pool:
        res = list(pool.map(evaluate, GRID))
    for r in sorted(res, key=lambda r: (r[3], r[4])):
        print(r)
    qc, ql, qp, f, pe = min(res, key=lambda r: (r[3], r[4]))
    (ROOT / "results" / "tuned_mpcc.json").write_text(json.dumps(
        {"q_c": qc, "q_l": ql, "q_p": qp, "fails": f, "path_err": pe, "grid": res,
         "held_out_seeds": list(SEEDS)}, indent=1))
    print("best", qc, ql, qp, f, pe)


if __name__ == "__main__":
    main()
