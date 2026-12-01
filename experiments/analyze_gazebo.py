#!/usr/bin/env python3
"""Analyse the Gazebo confirmation batch (results/gazebo_batch) against tier 1.

Per run (from the controller CSV, which logs odometry *and* p3d ground truth):
  rmse_gt / max_gt   tracking error of the TRUE pose (t in [5 s, T_ref])
  rmse_odom          tracking error the controller believes (odometry)
  drift_final/max    |odometry - ground truth|
  min_clearance      true footprint-to-obstacle distance, collisions, success
  solve statistics
Paired with the kinematic benchmark (same family / seed / controller) and the
LiDAR detection logs.

  python3 experiments/analyze_gazebo.py
Outputs: results/gazebo_runs.csv, results/tables/gazebo_*.md, report/tables/gazebo*.tex,
         results/figures/gazebo_vs_kinematic.{pdf,png} (+ copy in report/figures)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "tb3_mpc"))
sys.path.insert(0, str(ROOT / "experiments"))

import analyze as A  # noqa: E402  (style, colours, table helpers)
from tb3_mpc.core.model import BURGER  # noqa: E402
from tb3_mpc.core.scenarios import make_scenario, reference_frame_in, transform_points  # noqa: E402

plt = A.plt
BATCH = ROOT / "results" / "gazebo_batch"
TRANSIENT = 5.0


def _ncell(pair: pd.DataFrame) -> str:
    n = pair.groupby(["suite", "family", "variant"]).size()
    return f"{n.min()}" if n.min() == n.max() else f"{n.min()}--{n.max()}"


def run_metrics(meta: dict) -> dict:
    d = pd.read_csv(BATCH / meta["csv"])
    d = d[d.state == "running"]
    m = (d.t >= TRANSIENT) & (d.t <= meta["ref_duration"])
    e_gt = np.hypot(d.gt_x - d.xr, d.gt_y - d.yr)
    e_od = np.hypot(d.x - d.xr, d.y - d.yr)
    drift = np.hypot(d.x - d.gt_x, d.y - d.gt_y)
    last = d.iloc[-1]
    out = {
        "rmse_gt": float(np.sqrt(np.mean(e_gt[m] ** 2))), "max_gt": float(e_gt[m].max()),
        "rmse_odom": float(np.sqrt(np.mean(e_od[m] ** 2))),
        "final_err_gt": float(np.hypot(last.gt_x - last.xr, last.gt_y - last.yr)),
        "drift_final": float(drift.iloc[-1]), "drift_max": float(drift.max()),
        "solve_mean_ms": float(d.solve_ms.mean()), "solve_p95_ms": float(d.solve_ms.quantile(0.95)),
        "deadline_misses": int((d.solve_ms > 100).sum()),
        "loop_dt_max": float(d.t.diff().max()),
    }
    if meta["obstacles"]:
        sc = make_scenario(meta["family"], meta["seed"], n_obstacles=len(meta["obstacles"]))
        T = reference_frame_in(np.zeros(3), sc["ref"], sc["offset"])     # robot spawned at the world origin
        obs = transform_points(T, np.asarray(meta["obstacles"]))
        clear = np.min(np.hypot(d.gt_x.values[:, None] - obs[None, :, 0], d.gt_y.values[:, None] - obs[None, :, 1])
                       - obs[None, :, 2] - BURGER.robot_radius, axis=1)
        out["min_clearance"] = float(clear.min())
        out["collided"] = bool(clear.min() < 0)
        out["success"] = (not out["collided"]) and out["final_err_gt"] < 0.15
    else:
        out["success"] = out["max_gt"] < 0.5
    return out


def main():
    metas = [json.loads(p.read_text()) for p in sorted(BATCH.glob("*.json"))]
    if not metas:
        sys.exit("no runs in results/gazebo_batch (run experiments/gazebo_batch.py first)")
    rows = [{**{k: m[k] for k in ("suite", "family", "seed", "variant")}, **run_metrics(m)} for m in metas]
    gz = pd.DataFrame(rows)
    gz.to_csv(ROOT / "results" / "gazebo_runs.csv", index=False)
    print(f"{len(gz)} Gazebo runs")

    # ---------------- pair with tier 1 (kinematic simulator)
    kin = pd.concat([pd.read_csv(ROOT / "results" / "tracking.csv").assign(suite="tracking"),
                     pd.read_csv(ROOT / "results" / "obstacles.csv").assign(suite="obstacles")])
    kin = kin[["suite", "family", "seed", "variant", "rmse_pos", "success", "min_clearance"]].rename(
        columns={"rmse_pos": "rmse_kin", "success": "success_kin", "min_clearance": "clear_kin"})
    pair = gz.merge(kin, on=["suite", "family", "seed", "variant"], how="left")

    summ = []
    for (suite, fam, v), d in pair.groupby(["suite", "family", "variant"], sort=False):
        r = {"suite": suite, "family": fam, "controller": A.LABELS[v], "n": len(d),
             "kinematic RMSE [mm]": f"{1e3 * d.rmse_kin.median():.2f}",
             "Gazebo RMSE true [mm]": f"{1e3 * d.rmse_gt.median():.1f}",
             "Gazebo RMSE odom [mm]": f"{1e3 * d.rmse_odom.median():.1f}",
             "odom drift end [mm]": f"{1e3 * d.drift_final.median():.1f}",
             "success kin/Gz [%]": f"{100 * d.success_kin.mean():.0f} / {100 * d.success.mean():.0f}",
             "solve p95 [ms]": f"{d.solve_p95_ms.median():.1f}" if v.startswith("nmpc") else "-"}
        if suite == "obstacles":
            r["min clearance kin/Gz [cm]"] = f"{100 * d.clear_kin.median():.1f} / {100 * d.min_clearance.median():.1f}"
            r["collisions"] = int(d.collided.sum())
        summ.append(r)
    S = pd.DataFrame(summ)
    A.TAB.mkdir(parents=True, exist_ok=True)
    (A.TAB / "gazebo_summary.md").write_text("**Gazebo vs kinematic simulator, same seeds (medians)**\n\n"
                                             + S.to_markdown(index=False) + "\n")
    print(S.to_string(index=False))

    # rank agreement: does Gazebo order controllers the same way as tier 1?
    agree = []
    for (suite, fam), d in pair.groupby(["suite", "family"]):
        k = d.groupby("variant").rmse_kin.median().rank()
        g = d.groupby("variant").rmse_gt.median().rank()
        agree.append(f"{suite}/{fam}: kinematic order {list(k.sort_values().index)}, Gazebo order {list(g.sort_values().index)}")
    (A.TAB / "gazebo_rank_agreement.md").write_text("\n".join(f"- {a}" for a in agree) + "\n")

    # ---------------- report tables
    tr = []
    for (suite, fam, v), d in pair.groupby(["suite", "family", "variant"], sort=False):
        cells = [fam.replace("_", " ") + (" + obst." if suite == "obstacles" else ""), A.LABELS[v],
                 f"{1e3 * d.rmse_kin.median():.2f}", f"{1e3 * d.rmse_gt.median():.1f}",
                 f"{1e3 * d.rmse_odom.median():.1f}", f"{1e3 * d.drift_final.median():.1f}",
                 f"{100 * d.success_kin.mean():.0f} / {100 * d.success.mean():.0f}"]
        tr.append(cells)
    A.REPORT.joinpath("tables").mkdir(parents=True, exist_ok=True)
    A._tex_table(A.REPORT / "tables" / "gazebo.tex",
                 f"Gazebo confirmation runs (headless, encoder odometry, LiDAR obstacle extraction, \\SI{{10}}{{Hz}} "
                 f"ROS~2 loop) on the same seeds as the kinematic study ({_ncell(pair)} seeds per cell, medians). "
                 "``true'' uses the p3d ground-truth pose; ``odom'' is what the controller sees.",
                 "tab:gazebo", "llrrrrr",
                 "reference & controller & kin.\\ RMSE [mm] & Gz RMSE true [mm] & Gz RMSE odom [mm] "
                 "& odom drift [mm] & success kin./Gz [\\%]", tr)

    # ---------------- LiDAR detection accuracy
    lid = [pd.read_csv(BATCH / m["lidar_csv"]) for m in metas if m.get("lidar_csv") and (BATCH / m["lidar_csv"]).exists()]
    if lid:
        L = pd.concat(lid, ignore_index=True)
        bins = [0, 0.5, 1.0, 1.5, 2.0, 3.0]
        L["range_bin"] = pd.cut(L.true_range, bins)
        lr = []
        for b, d in L.groupby("range_bin", observed=True):
            lr.append([f"{b.left:.1f}--{b.right:.1f}", str(len(d)), f"{100 * d.detected.mean():.1f}",
                       f"{100 * d.center_err.median():.1f}", f"{100 * d.center_err.quantile(0.95):.1f}",
                       f"{100 * d.radius_err.median():+.1f}"])
        per_scan = L.groupby("stamp").n_false_pos.first()
        lr.append(["all", str(len(L)), f"{100 * L.detected.mean():.1f}", f"{100 * L.center_err.median():.1f}",
                   f"{100 * L.center_err.quantile(0.95):.1f}", f"{100 * L.radius_err.median():+.1f}"])
        A._tex_table(A.REPORT / "tables" / "gazebo_lidar.tex",
                     "LiDAR obstacle extraction in Gazebo vs ground truth (true obstacles moved into the scan frame "
                     f"with the ground-truth pose). False positives: {per_scan.mean():.2f} per scan.",
                     "tab:lidar", "lrrrrr",
                     "surface range [m] & samples & detected [\\%] & centre err.\\ median [cm] & p95 [cm] "
                     "& radius err.\\ median [cm]", lr)
        (A.TAB / "gazebo_lidar.md").write_text(pd.DataFrame(lr, columns=["range", "n", "detected %", "centre med cm",
                                                                         "centre p95 cm", "radius med cm"]).to_markdown(index=False)
                                               + f"\n\nfalse positives per scan: {per_scan.mean():.3f}\n")

    # ---------------- figure: paired kinematic vs Gazebo RMSE
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.3))
    for ax, suite in zip(axes, ["tracking", "obstacles"]):
        d = pair[pair.suite == suite]
        for v in d.variant.unique():
            dv = d[d.variant == v]
            ax.scatter(1e3 * dv.rmse_kin, 1e3 * dv.rmse_gt, s=14, color=A.COLORS[v], label=A.LABELS[v],
                       edgecolor="white", linewidth=0.5)
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlabel("kinematic simulator RMSE [mm]")
        ax.set_title(suite)
    axes[0].set_ylabel("Gazebo RMSE, true pose [mm]")
    for ax in axes:
        ax.legend(fontsize=6.5, loc="lower right")
    A.save(fig, "gazebo_vs_kinematic")
    (A.REPORT / "figures" / "gazebo_vs_kinematic.pdf").write_bytes((A.FIG / "gazebo_vs_kinematic.pdf").read_bytes())


if __name__ == "__main__":
    main()
