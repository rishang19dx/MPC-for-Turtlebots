#!/usr/bin/env python3
"""Summarise TurtleBot 4 hardware runs (controller CSV logs, one row per 10 Hz tick).

  python3 experiments/analyze_hardware.py robot1            # copies ~/tb3_mpc_logs/real/*.csv first
Outputs: results/hardware/<robot>/  (log copies), results/tables/hardware_<robot>.md,
         results/figures/hardware_<robot>.{pdf,png}

Errors are relative to the robot's own odometry (what the controller sees). There is no ground
truth on the hardware, so odometry drift is not included; compare the end pose with a tape
measurement for that.
"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "tb3_mpc"))
sys.path.insert(0, str(ROOT / "experiments"))
import analyze as A  # noqa: E402  (style, colours)
from tb3_mpc.core.references import make_reference  # noqa: E402

plt = A.plt
LOGS = Path.home() / "tb3_mpc_logs" / "real"
TRANSIENT = 5.0


def run_metrics(d: pd.DataFrame, t_ref: float) -> dict:
    e = np.hypot(d.x - d.xr, d.y - d.yr)
    m = (d.t >= TRANSIENT) & (d.t <= t_ref)
    dt = np.diff(d.t)
    stop = d[(d.t > 5) & (d.v.abs() < 1e-3) & (d.fallback == "brake")]
    return {
        "duration_s": float(d.t.max()),
        "rmse_mm": float(1e3 * np.sqrt((e[m] ** 2).mean())),
        "max_mm": float(1e3 * e[m].max()),
        "final_mm": float(1e3 * e.iloc[-1]),
        "solve_med_ms": float(d.solve_ms.median()),
        "solve_p95_ms": float(d.solve_ms.quantile(0.95)),
        "solve_max_ms": float(d.solve_ms.max()),
        "solver_failures": int((d.success == 0).sum()),
        "brake_ticks": int((d.fallback == "brake").sum()),
        "loop_dt_max_ms": float(1e3 * dt.max()),
        "odom_age_med_ms": float(1e3 * d.odom_age.median()),
        "min_clearance_m": float(d.min_clearance.min()),
        "w_abs_max": float(d.w.abs().max()),
        "first_brake_s": float(stop.t.min()) if len(stop) else np.nan,
    }


def main():
    robot = sys.argv[1] if len(sys.argv) > 1 else "robot1"
    out = ROOT / "results" / "hardware" / robot
    out.mkdir(parents=True, exist_ok=True)
    # runs named tb4_* predate the per-robot session script and were all on robot1
    prefixes = (f"{robot}_",) + (("tb4_",) if robot == "robot1" else ())
    for f in sorted(LOGS.glob("*.csv")):
        name = f.name.split("_", 2)[2]
        if name.startswith(prefixes) and not (out / f.name).exists():
            shutil.copy2(f, out / f.name)
    files = sorted(out.glob("*.csv"))
    if not files:
        sys.exit(f"no runs for {robot} in {LOGS}")
    t_ref = make_reference({"type": "figure8", "a": 0.8}).duration

    rows, runs = [], []
    for f in files:
        d = pd.read_csv(f)
        stamp = f"{f.name[9:11]}:{f.name[11:13]}"
        r = {"run": stamp, **run_metrics(d, t_ref)}
        rows.append(r)
        runs.append((stamp, d))
    S = pd.DataFrame(rows)
    A.TAB.mkdir(parents=True, exist_ok=True)
    fmt = {"duration_s": "{:.1f}", "rmse_mm": "{:.1f}", "max_mm": "{:.0f}", "final_mm": "{:.0f}",
           "solve_med_ms": "{:.1f}", "solve_p95_ms": "{:.1f}", "solve_max_ms": "{:.0f}", "loop_dt_max_ms": "{:.0f}",
           "odom_age_med_ms": "{:.0f}", "min_clearance_m": "{:.2f}", "w_abs_max": "{:.2f}", "first_brake_s": "{:.0f}"}
    T = S.copy()
    for k, f_ in fmt.items():
        T[k] = T[k].map(lambda v, f_=f_: "-" if pd.isna(v) else f_.format(v))
    (A.TAB / f"hardware_{robot}.md").write_text(
        f"**TurtleBot 4 {robot}: NMPC-CBF figure-8 (a = 0.8 m, {t_ref:.1f} s), errors vs odometry, "
        f"RMSE/max over t in [{TRANSIENT:.0f} s, {t_ref:.0f} s]**\n\n" + T.to_markdown(index=False) + "\n")
    print(T.to_string(index=False))

    # ---------------- figure: path per run + error and clearance over time
    n = len(runs)
    fig, axes = plt.subplots(2, n, figsize=(2.6 * n, 5.0), squeeze=False)
    for i, (stamp, d) in enumerate(runs):
        ax = axes[0, i]
        ax.plot(d.xr, d.yr, "--", color=A.MUTED, lw=1, label="reference")
        ax.plot(d.x, d.y, color=A.COLORS["nmpc"], lw=1.4, label="driven (odom)")
        ax.plot(d.x.iloc[0], d.y.iloc[0], "o", color=A.INK, ms=3)
        ax.set_aspect("equal")
        ax.set_title(f"{stamp}  RMSE {S.rmse_mm[i]:.0f} mm", fontsize=8)
        ax.tick_params(labelsize=6)
        ax = axes[1, i]
        e = 1e3 * np.hypot(d.x - d.xr, d.y - d.yr)
        ax.semilogy(d.t, np.maximum(e, 0.1), color=A.COLORS["nmpc"], lw=1)
        bad = d.fallback != "none"
        if bad.any():
            ax.scatter(d.t[bad], np.maximum(e[bad], 0.1), s=3, color="#e34948", zorder=3, label="solver fallback")
        ax2 = ax.twinx()
        ax2.plot(d.t, d.min_clearance, color=A.COLORS["smc"], lw=0.8, alpha=0.8)
        ax2.axhline(0, color=A.COLORS["smc"], lw=0.6, ls=":")
        ax2.set_ylim(-0.4, 1.5)
        ax2.tick_params(labelsize=6, colors=A.COLORS["smc"])
        ax.set_xlabel("t [s]", fontsize=7)
        ax.tick_params(labelsize=6)
        if i == 0:
            ax.set_ylabel("position error [mm]", fontsize=7)
            axes[0, 0].legend(fontsize=6, loc="lower left")
        if i == n - 1:
            ax2.set_ylabel("min clearance [m]", fontsize=7, color=A.COLORS["smc"])
        if bad.any():
            ax.legend(fontsize=6, loc="upper left")
    A.save(fig, f"hardware_{robot}")
    (A.REPORT / "figures").mkdir(parents=True, exist_ok=True)
    (A.REPORT / "figures" / f"hardware_{robot}.pdf").write_bytes((A.FIG / f"hardware_{robot}.pdf").read_bytes())

    # ---------------- compact paths-only figure (slides)
    fig, axes = plt.subplots(1, n, figsize=(2.3 * n, 2.45), squeeze=False)
    for i, (stamp, d) in enumerate(runs):
        ax = axes[0, i]
        ax.plot(d.xr, d.yr, "--", color=A.MUTED, lw=1, label="reference")
        ax.plot(d.x, d.y, color=A.COLORS["nmpc"], lw=1.5, label="driven (odometry)")
        bad = d.fallback == "brake"
        if bad.any():
            ax.plot(d.x[bad], d.y[bad], ".", color="#e34948", ms=3, label="solver brake")
        ax.set_aspect("equal")
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_visible(False)
        ax.set_title(f"{stamp}   RMSE {S.rmse_mm[i]:.0f} mm", fontsize=9)
    axes[0, 0].legend(fontsize=6.5, loc="lower left", frameon=False)
    A.save(fig, f"hardware_{robot}_paths")

    # ---------------- LaTeX table
    rows_tex = []
    for r in rows:
        rows_tex.append([r["run"], f"{r['rmse_mm']:.1f}", f"{r['max_mm']:.0f}", f"{r['final_mm']:.0f}",
                         f"{r['solve_med_ms']:.1f}", f"{r['solve_p95_ms']:.1f}", str(r["solver_failures"]),
                         f"{round(r['min_clearance_m'], 2) + 0.0:.2f}", f"{r['w_abs_max']:.2f}"])
    A._tex_table(A.REPORT / "tables" / f"hardware_{robot}.tex",
                 f"TurtleBot 4 ({robot}) laps of the figure-8 ($a = 0.8$\,m, {t_ref:.1f}\,s) with NMPC-CBF and LiDAR "
                 "obstacles in a cluttered room. Errors are relative to the robot's odometry (no ground truth); RMSE and "
                 f"max over $t \\in [{TRANSIENT:.0f}, {t_ref:.0f}]$\,s, final at the end of the log. Clearance is to the "
                 "nearest inflated obstacle circle (negative: inside the inflation margin).",
                 f"tab:hardware_{robot}", "lrrrrrrrr",
                 "run & RMSE [mm] & max [mm] & final [mm] & solve med.\\ [ms] & p95 [ms] & solver fail. "
                 "& min.\\ clear.\\ [m] & max $|\\omega|$ [rad/s]", rows_tex)


if __name__ == "__main__":
    main()
