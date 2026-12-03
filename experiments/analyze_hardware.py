#!/usr/bin/env python3
"""Summarise TurtleBot 4 hardware runs (controller CSV logs, one row per 10 Hz tick).

  python3 experiments/analyze_hardware.py robot1            # copies ~/tb3_mpc_logs/real/*.csv first
Outputs: results/hardware/<robot>/  (log copies + .json settings sidecars), results/tables/hardware_<robot>.md,
         results/figures/hardware_<robot>.{pdf,png}, and results/hardware/RUN_LOG.md, which documents
         every hardware run and step test of every robot (settings, metrics, outcome, notes from
         results/hardware/run_notes.yaml).

Errors are relative to the robot's own odometry (what the controller sees). There is no ground
truth on the hardware, so odometry drift is not included; compare the end pose with a tape
measurement for that.
"""
from __future__ import annotations

import shutil
import sys
from pathlib import Path

import json
from datetime import datetime

import numpy as np
import pandas as pd
import yaml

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
        "final_brake_s": final_brake(d),
    }


def final_brake(d: pd.DataFrame) -> float:
    """Time from which every tick to the end of the log is a brake fallback (NaN if the run recovered)."""
    fb = (d.fallback == "brake").to_numpy()
    if not len(fb) or not fb[-1]:
        return np.nan
    ok = np.flatnonzero(~fb)
    return float(d.t.iloc[ok[-1] + 1]) if len(ok) else float(d.t.iloc[0])


def main():
    robot = sys.argv[1] if len(sys.argv) > 1 else "robot1"
    out = ROOT / "results" / "hardware" / robot
    out.mkdir(parents=True, exist_ok=True)
    # runs named tb4_* predate the per-robot session script and were all on robot1
    prefixes = (f"{robot}_",) + (("tb4_",) if robot == "robot1" else ())
    for f in sorted(LOGS.glob("*.csv")):
        name = f.name.split("_", 2)[2]
        side = f.with_suffix(".json")
        # custom run names: fall back on the command topic recorded in the sidecar
        if name.startswith(prefixes) or (side.exists() and f'"/{robot}/cmd_vel_safe"' in side.read_text()):
            if not (out / f.name).exists():
                shutil.copy2(f, out / f.name)
            if side.exists():   # rewritten at the end of the run, so refresh it
                shutil.copy2(side, out / side.name)
    files = sorted(out.glob("2*.csv"))   # run logs; step tests are step_*.csv
    if not files:
        sys.exit(f"no runs for {robot} in {LOGS}")
    t_ref = make_reference({"type": "figure8", "a": 0.8}).duration

    rows, runs = [], []
    for f in files:
        d = pd.read_csv(f)
        stamp = f"{int(f.name[6:8])}/{int(f.name[4:6])} {f.name[9:11]}:{f.name[11:13]}"
        r = {"run": stamp, **run_metrics(d, t_ref)}
        rows.append(r)
        runs.append((stamp, d))
    S = pd.DataFrame(rows)
    A.TAB.mkdir(parents=True, exist_ok=True)
    fmt = {"duration_s": "{:.1f}", "rmse_mm": "{:.1f}", "max_mm": "{:.0f}", "final_mm": "{:.0f}",
           "solve_med_ms": "{:.1f}", "solve_p95_ms": "{:.1f}", "solve_max_ms": "{:.0f}", "loop_dt_max_ms": "{:.0f}",
           "odom_age_med_ms": "{:.0f}", "min_clearance_m": "{:.2f}", "w_abs_max": "{:.2f}", "first_brake_s": "{:.0f}",
           "final_brake_s": "{:.0f}"}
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


# ---------------------------------------------------------------- run log (all robots)
def outcome(m: dict) -> str:
    if not np.isnan(m["final_brake_s"]):
        s = f"solver-cap brake from {m['final_brake_s']:.1f} s, did not recover"
    elif m["rmse_mm"] < 20:
        s = "clean lap"
    elif m["final_mm"] > 300:
        s = f"ended {m['final_mm'] / 1e3:.2f} m off the reference"
    else:
        s = "large tracking error"
    extra = []
    if m["solver_failures"]:
        extra.append(f"{m['solver_failures']} solver fallbacks")
    if m["solve_med_ms"] > 40:
        extra.append(f"slow solves (median {m['solve_med_ms']:.0f} ms)")
    return s + ("; " + ", ".join(extra) if extra else "")


def write_run_log():
    hw = ROOT / "results" / "hardware"
    notes = yaml.safe_load((hw / "run_notes.yaml").read_text()) if (hw / "run_notes.yaml").exists() else {}
    notes = notes or {}
    runs, steps = [], []
    for rdir in sorted(p for p in hw.iterdir() if p.is_dir()):
        for f in sorted(rdir.glob("2*.csv")):
            d = pd.read_csv(f)
            side = f.with_suffix(".json")
            meta = json.loads(side.read_text()) if side.exists() else {}
            par = meta.get("parameters", {})
            ref = json.loads(par["reference"]) if "reference" in par else (
                {"type": "figure8", "a": 0.8} if "fig8" in f.name else {"type": "?"})
            t_ref = make_reference(ref).duration if ref.get("type") != "?" else float(d.t.max())
            m = run_metrics(d, t_ref) if len(d) > 60 else None
            when = datetime.strptime(f.name[:15], "%Y%m%d_%H%M%S")
            runs.append(dict(f=f, robot=rdir.name, when=when, meta=meta, par=par, ref=ref, m=m,
                             ctrl=par.get("controller", f.stem.split("_")[-2]), n=notes.get(f.name, {})))
        for f in sorted(rdir.glob("step_*.csv")):
            d = pd.read_csv(f)
            moving = d[d.v > 0.05]
            steps.append(dict(f=f, robot=rdir.name, when=datetime.strptime(f.stem[5:], "%Y%m%d_%H%M%S"),
                              peak=d.v.max(), plateau=moving.v.median() if len(moving) else np.nan,
                              n=notes.get(f.name, {})))
    runs.sort(key=lambda r: r["when"])
    steps.sort(key=lambda r: r["when"])

    def ref_s(r):
        return ", ".join(f"{k} {v}" for k, v in r.items() if k != "type") and \
            f"{r['type']} ({', '.join(f'{k} = {v}' for k, v in r.items() if k != 'type')})" or r["type"]

    L = ["# Hardware run log", "",
         "Every TurtleBot 4 run and step test, generated by `experiments/analyze_hardware.py` from the logs in "
         "this folder. Do not edit by hand: observations go in [run_notes.yaml](run_notes.yaml), and runs from "
         "2026-12-03 on also carry their settings and launch notes in the `.json` next to each log.", "",
         "Errors are relative to the robot's own odometry (no ground truth); RMSE and max over t in "
         f"[{TRANSIENT:.0f} s, end of reference].", "",
         "| # | date | robot | controller | reference | delay comp. | RMSE [mm] | max [mm] | final [mm] "
         "| solve med / p95 [ms] | fallbacks | outcome |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for i, r in enumerate(runs, 1):
        m, dc = r["m"], r["par"].get("delay_compensation")
        dc_s = f"{dc:.2f} s" if dc is not None else "n/r"
        if m is None:
            L.append(f"| {i} | {r['when']:%Y-%m-%d %H:%M} | {r['robot']} | {r['ctrl']} | {ref_s(r['ref'])} | {dc_s} "
                     "| – | – | – | – | – | too short to score |")
            continue
        L.append(f"| {i} | {r['when']:%Y-%m-%d %H:%M} | {r['robot']} | {r['ctrl']} | {ref_s(r['ref'])} | {dc_s} "
                 f"| {m['rmse_mm']:.1f} | {m['max_mm']:.0f} | {m['final_mm']:.0f} "
                 f"| {m['solve_med_ms']:.1f} / {m['solve_p95_ms']:.1f} | {m['solver_failures']} "
                 f"| {outcome(m)} |")
    L += ["", "n/r: not recorded (runs before the settings sidecar existed).", ""]
    for i, r in enumerate(runs, 1):
        m, par, meta = r["m"], r["par"], r["meta"]
        L += [f"## {i}. {r['when']:%Y-%m-%d %H:%M} · {r['robot']} · {r['ctrl']} · {ref_s(r['ref'])}", "",
              f"- Log: [{r['robot']}/{r['f'].name}]({r['robot']}/{r['f'].name})"
              + (f" · settings: [{r['f'].with_suffix('.json').name}]({r['robot']}/{r['f'].with_suffix('.json').name})"
                 if meta else "")]
        if par:
            keys = ["controller", "reference", "delay_compensation", "use_obstacles", "safety_filter", "robot_model",
                    "cmd_vel_topic", "proximity_stop_distance", "self_filter_range"]
            L.append("- Settings: " + ", ".join(f"`{k}={par[k]}`" for k in keys if k in par)
                     + (f", code `{meta['git_commit']}`" if meta.get("git_commit") else ""))
            if meta.get("end"):
                L.append(f"- Ended {meta['end'][11:]} in state `{meta.get('final_state', '?')}`")
        elif r["n"].get("settings"):
            L.append(f"- Settings: {r['n']['settings']}")
        if m:
            L.append(f"- Result: {outcome(m)}. RMSE {m['rmse_mm']:.1f} mm, max {m['max_mm']:.0f} mm, final "
                     f"{m['final_mm']:.0f} mm; solve median {m['solve_med_ms']:.1f} ms, p95 {m['solve_p95_ms']:.1f} ms, "
                     f"max {m['solve_max_ms']:.0f} ms; {m['solver_failures']} solver fallbacks, {m['brake_ticks']} brake "
                     f"ticks; min clearance {m['min_clearance_m']:.2f} m; max |w| {m['w_abs_max']:.2f} rad/s; "
                     f"odometry age median {m['odom_age_med_ms']:.0f} ms; duration {m['duration_s']:.0f} s.")
        if par.get("notes"):
            L.append(f"- Notes at launch: {par['notes']}")
        if r["n"].get("notes"):
            L.append(f"- Notes: {r['n']['notes']}")
        L.append("")
    if steps:
        L += ["## Step tests", "", "0.15 m/s forward command for 3 s (`experiments/hw_step_test.py`); speed from odometry.", "",
              "| date | robot | file | peak v [m/s] | plateau median v [m/s] | notes |", "|---|---|---|---|---|---|"]
        for s_ in steps:
            L.append(f"| {s_['when']:%Y-%m-%d %H:%M} | {s_['robot']} | [{s_['f'].name}]({s_['robot']}/{s_['f'].name}) "
                     f"| {s_['peak']:.3f} | {s_['plateau']:.3f} | {s_['n'].get('notes', '')} |")
        L.append("")
    (hw / "RUN_LOG.md").write_text("\n".join(L))
    print(f"wrote {hw / 'RUN_LOG.md'} ({len(runs)} runs, {len(steps)} step tests)")


if __name__ == "__main__":
    main()
    write_run_log()
