#!/usr/bin/env python3
"""Tune the wheel-scale RLS (window W, forgetting lambda) on held-out seeds 100-107.

Objective: mean over conditions of log(RMSE) for nominal, wheel asymmetry 0.05,
symmetric wheel error 0.10 and pose noise 0.01 (so a setting that helps the wheel
cases but hurts nominal/noise is penalised). Writes results/tuned_adaptation.json.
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
sys.path.insert(0, str(ROOT / "experiments"))
import run_benchmark as B  # noqa: E402
from tb3_mpc.core import make_controller  # noqa: E402
from tb3_mpc.core.metrics import episode_metrics  # noqa: E402
from tb3_mpc.core.scenarios import make_scenario  # noqa: E402
from tb3_mpc.core.simulator import PlantConfig, run_episode  # noqa: E402

SEEDS = range(100, 108)
CONDS = {"nominal": {}, "wheel_asym_0.05": dict(wheel_scale_r=1.05, wheel_scale_l=0.95),
         "wheel_sym_0.10": dict(wheel_scale_r=0.9, wheel_scale_l=0.9),
         "noise_0.01": dict(pos_noise=0.01, th_noise=0.025)}
GRID = list(itertools.product([3, 5, 10], [0.95, 0.98, 0.99, 0.995]))


def evaluate(arg):
    W, lam = arg
    params = {**B.TUNED["nmpc"], "obstacle_mode": "none", "max_wall_time": 1.0,
              "adapt_wheels": True, "adapt_window": W, "adapt_forgetting": lam}
    c = make_controller("nmpc", params)
    out = {}
    for name, pc in CONDS.items():
        r = []
        for s in SEEDS:
            sc = make_scenario("random_spline", s)
            log = run_episode(c, sc["ref"], sc["x0"], plant=PlantConfig(**pc), seed=s)
            r.append(episode_metrics(log, B.TRANSIENT)["rmse_pos"])
        out[name] = float(np.mean(np.log(r)))
    return W, lam, out


def main():
    with ProcessPoolExecutor(12) as pool:
        res = list(pool.map(evaluate, GRID))
    best = min(res, key=lambda r: np.mean(list(r[2].values())))
    for W, lam, o in res:
        print(W, lam, {k: round(float(np.exp(v)) * 1e3, 3) for k, v in o.items()}, round(np.mean(list(o.values())), 3))
    W, lam, _ = best
    (ROOT / "results" / "tuned_adaptation.json").write_text(json.dumps(
        {"adapt_window": W, "adapt_forgetting": lam, "grid": [[w, l, o] for w, l, o in res],
         "held_out_seeds": list(SEEDS)}, indent=1))
    print("best", W, lam)


if __name__ == "__main__":
    main()
