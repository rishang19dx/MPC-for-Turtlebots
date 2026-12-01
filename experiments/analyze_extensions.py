#!/usr/bin/env python3
"""Tables and figures for the extension studies (they never touch the main study's outputs).

  adaptation   results/adaptation.csv (+ robustness.csv, paired)  -> ext_adaptation.*
  dynamic      results/dynamic.csv                                 -> ext_dynamic.*
  pathfollow   results/pathfollow.csv                              -> ext_pathfollow.*
  solvers      results/solvers.csv                                 -> ext_solvers.*

  python3 experiments/analyze_extensions.py [study ...]
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import wilcoxon

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "experiments"))
import analyze as A  # noqa: E402

plt = A.plt
RES = ROOT / "results"
COLORS = {**A.COLORS, "nmpc_adapt": "#00a2b8", "nmpc_cbf_pred": "#2a78d6", "nmpc_cbf_static": "#9dbfe9",
          "mpcc": "#6250d6", "mpcc_cbf": "#6250d6"}
LABELS = {**A.LABELS, "nmpc_adapt": "NMPC + wheel RLS", "nmpc_cbf_pred": "NMPC-CBF + prediction",
          "nmpc_cbf_static": "NMPC-CBF (static)", "mpcc": "MPCC", "mpcc_cbf": "MPCC-CBF"}


def save(fig, name: str) -> None:
    A.save(fig, name)
    (A.REPORT / "figures").mkdir(parents=True, exist_ok=True)
    (A.REPORT / "figures" / f"{name}.pdf").write_bytes((A.FIG / f"{name}.pdf").read_bytes())


def _write(name: str, md_title: str, df: pd.DataFrame, tex_caption: str, label: str, colspec: str,
           header: str, rows: list[list[str]], note: str | None = None) -> None:
    A.TAB.mkdir(parents=True, exist_ok=True)
    (A.TAB / f"{name}.md").write_text(f"**{md_title}**\n\n" + df.to_markdown(index=False) + "\n")
    A._tex_table(A.REPORT / "tables" / f"{name}.tex", tex_caption, label, colspec, header, rows, note)
    print(f"  table {name}")


def _holm_p(pairs: list[tuple[np.ndarray, np.ndarray]]) -> list[float]:
    raw = []
    for a, b in pairs:
        ok = np.isfinite(a) & np.isfinite(b)
        raw.append(wilcoxon(a[ok], b[ok]).pvalue if ok.sum() > 5 and np.any(a[ok] != b[ok]) else 1.0)
    return list(A.holm(raw))


# ---------------------------------------------------------------- adaptation
def adaptation() -> None:
    ad = pd.read_csv(RES / "adaptation.csv")
    rb = pd.read_csv(RES / "robustness.csv")
    conds = [("wheel_asym", 0.0), ("wheel_asym", 0.02), ("wheel_asym", 0.05), ("wheel_sym", 0.05),
             ("wheel_sym", 0.10), ("noise", 0.005), ("noise", 0.01), ("noise", 0.02)]
    d = pd.concat([rb[rb.perturbation.isin(["wheel_asym", "wheel_sym", "noise"])], ad])
    variants = ["nmpc", "nmpc_adapt", "kanayama", "samson", "smc"]
    piv = {c: d[(d.perturbation == c[0]) & np.isclose(d.level, c[1])].pivot_table(
        index="seed", columns="variant", values="rmse_pos") for c in conds}
    pvals = _holm_p([(piv[c]["nmpc_adapt"].values, piv[c]["nmpc"].values) for c in conds])
    names = {"wheel_asym": "wheel asymmetry", "wheel_sym": "wheel radius (both)", "noise": "pose noise [m]"}
    rows, md = [], []
    for c, p in zip(conds, pvals):
        med = {v: 1e3 * piv[c][v].median() for v in variants}
        best = min(med, key=med.get)
        cells = [f"{names[c[0]]} {c[1]:g}"]
        for v in variants:
            s = f"{med[v]:.2f}"
            cells.append(f"\\textbf{{{s}}}" if v == best else s)
        frac = (piv[c]["nmpc_adapt"] < piv[c]["nmpc"]).mean()
        cells += [f"{100 * frac:.0f}", "$<$0.001" if p < 1e-3 else f"{p:.2g}"]
        rows.append(cells)
        md.append({"condition": f"{names[c[0]]} {c[1]:g}", **{LABELS[v]: f"{med[v]:.3f}" for v in variants},
                   "adapt better [% seeds]": f"{100 * frac:.0f}", "p (Holm)": f"{p:.2g}"})
    _write("ext_adaptation", "Online wheel-scale adaptation: median position RMSE [mm], 30 paired seeds",
           pd.DataFrame(md),
           "Online wheel-scale identification (RLS) for the NMPC, random splines, 30 paired seeds: median position "
           "RMSE [mm]; bold = best per row. Last columns: share of seeds where adaptation beats the plain NMPC, and "
           "Holm-corrected paired Wilcoxon $p$ (adaptive vs plain NMPC). The baselines' columns are the main "
           "robustness study's runs on the same seeds.",
           "tab:adaptation", "lrrrrrrr",
           "condition & NMPC & NMPC + RLS & Kanayama & Samson & SMC & RLS better [\\%] & $p$", rows)

    fig, axes = plt.subplots(1, 3, figsize=(7.4, 2.6))
    for ax, pert, title in zip(axes, ["wheel_asym", "wheel_sym", "noise"],
                               ["wheel asymmetry", "both wheel radii", "pose noise"]):
        sub = d[d.perturbation == pert]
        if pert == "wheel_sym":
            sub = pd.concat([sub, d[(d.perturbation == "wheel_asym") & (d.level == 0)].assign(perturbation="wheel_sym")])
        for v in ["nmpc", "nmpc_adapt", "smc"]:
            g = sub[sub.variant == v].groupby("level").rmse_pos
            lv = g.median().index.values
            ax.plot(lv, 1e3 * g.median().values, marker="o", ms=3.5, color=COLORS[v], label=LABELS[v])
            ax.fill_between(lv, 1e3 * g.quantile(0.25).values, 1e3 * g.quantile(0.75).values,
                            color=COLORS[v], alpha=0.15, linewidth=0)
        ax.set_yscale("log")
        ax.set_title(title)
        ax.set_xlabel("level")
    axes[0].set_ylabel("position RMSE [mm]")
    axes[0].legend(fontsize=7)
    save(fig, "ext_adaptation")


# ---------------------------------------------------------------- dynamic obstacles
def dynamic() -> None:
    d = pd.read_csv(RES / "dynamic.csv")
    order = ["nmpc_cbf_pred", "nmpc_cbf", "kanayama_cbfqp", "samson_cbfqp", "smc_cbfqp"]
    lab = {**LABELS, "nmpc_cbf": "NMPC-CBF (static assumption)"}
    rows, md = [], []
    for band, rng in [("slow", "5--10"), ("fast", "10--15")]:
        for v in order:
            g = d[(d.level == band) & (d.variant == v)]
            r = [f"{rng} cm/s" if v == order[0] else "", lab[v], f"{100 * g.success.mean():.0f}",
                 f"{100 * g.collided.mean():.0f}", f"{100 * g.min_clearance.median():.1f}",
                 f"{100 * g.final_pos_error.median():.1f}"]
            rows.append(r)
            md.append(dict(zip(["obstacle speed", "controller", "success %", "collisions %",
                                "min clearance med [cm]", "final error med [cm]"], [rng.replace("--", "-") + " cm/s"] + r[1:])))
    ve = d.vel_err_median.median(), d.vel_err_p95.median()
    _write("ext_dynamic", "Moving obstacles: two obstacles crossing a random spline, 30 seeds per speed band",
           pd.DataFrame(md),
           "Moving obstacles (two cylinders crossing a random spline at constant velocity, timed to meet the "
           "reference; 30 seeds per speed band). Every arm perceives them through the simulated LiDAR and the same "
           "constant-velocity tracker; the baselines' CBF-QP uses the tracked velocity in $\\dot h$. "
           f"Tracker velocity error: median {100 * ve[0]:.1f}\\,cm/s (95th percentile {100 * ve[1]:.1f}\\,cm/s).",
           "tab:dynamic", "llrrrr",
           "obstacle speed & controller & success [\\%] & collisions [\\%] & min.\\ clearance [cm] & final error [cm]", rows)

    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.6), sharey=True)
    for ax, band, ttl in zip(axes, ["slow", "fast"], ["obstacles 5-10 cm/s", "obstacles 10-15 cm/s"]):
        g = d[d.level == band].groupby("variant")
        x = np.arange(len(order))
        succ = [100 * g.success.mean()[v] for v in order]
        coll = [100 * g.collided.mean()[v] for v in order]
        ax.bar(x - 0.2, succ, 0.38, color=[COLORS["nmpc_cbf_static"] if v == "nmpc_cbf" else COLORS[v] for v in order],
               label="success")
        ax.bar(x + 0.2, coll, 0.38, color="#e34948", alpha=0.75, label="collision")
        ax.set_xticks(x)
        ax.set_xticklabels(["NMPC\n+pred.", "NMPC\nstatic", "Kanayama\n+QP", "Samson\n+QP", "SMC\n+QP"], fontsize=7)
        ax.set_title(ttl)
    axes[0].set_ylabel("% of 30 runs")
    axes[1].legend(fontsize=7)
    save(fig, "ext_dynamic")


# ---------------------------------------------------------------- path following (MPCC)
def pathfollow() -> None:
    d = pd.read_csv(RES / "pathfollow.csv")
    cells = [("random_spline", 2, "nmpc_cbf", "mpcc_cbf", "random spline + 2 obst."),
             ("point_to_point", 2, "nmpc_cbf", "mpcc_cbf", "point-to-point + 2 obst."),
             ("random_spline", 0, "nmpc", "mpcc", "random spline, no obst.")]
    pairs, keys = [], []
    for fam, n, a, b, _ in cells:
        g = d[(d.family == fam) & (d.n_obstacles == n)]
        pv = g.pivot_table(index="seed", columns="variant", values="path_err_clear_mean")
        pairs.append((pv[b].values, pv[a].values))
        keys.append((fam, n))
    pvals = _holm_p(pairs)
    rows, md = [], []
    for (fam, n, a, b, name), p in zip(cells, pvals):
        for v in (a, b):
            g = d[(d.family == fam) & (d.n_obstacles == n) & (d.variant == v)]
            late = (g.time_to_goal - g.ref_duration)
            r = [name if v == a else "", "tracking NMPC" if v == a else "MPCC (path following)",
                 f"{100 * g.success.mean():.0f}", f"{int(g.collided.sum())}",
                 f"{1e3 * g.path_err_mean.median():.1f}", f"{1e3 * g.path_err_clear_mean.median():.1f}",
                 f"{1e3 * g.path_err_max.median():.0f}",
                 f"{late.median():+.1f}" if late.notna().any() else "-",
                 ("$<$0.001" if p < 1e-3 else f"{p:.2g}") if v == b else ""]
            rows.append(r)
            md.append(dict(zip(["scenario", "controller", "success %", "collisions", "path err mean [mm]",
                                "path err away from obstacles [mm]", "path err max [mm]",
                                "time to goal - T_ref [s]", "p (Holm, away-from-obstacle error)"], r)))
    _write("ext_pathfollow", "Trajectory tracking vs path following (MPCC), 30 seeds per scenario", pd.DataFrame(md),
           "Trajectory tracking (NMPC) vs path following (MPCC) on the same scenarios (30 seeds each). Path error "
           "is the geometric distance to the reference path (time ignored), median over seeds of the per-run mean "
           "after \\SI{5}{s}; ``away from obstacles'' only counts samples more than \\SI{0.5}{m} from every obstacle "
           "surface, which isolates the chord-cutting after a detour. Time to goal is relative to the reference "
           "duration. $p$: Holm-corrected paired Wilcoxon on the away-from-obstacle error.",
           "tab:pathfollow", "llrrrrrrr",
           "scenario & controller & success [\\%] & coll. & path err.\\ [mm] & away from obst.\\ [mm] & max [mm] "
           "& $t_\\mathrm{goal}-T$ [s] & $p$", rows)
    tr = np.load(RES / "traces" / "pathfollow.npz", allow_pickle=True)
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.3))
    for ax, seed in zip(axes, [0, 1]):
        for v in ["nmpc_cbf", "mpcc_cbf"]:
            k = f"family=random_spline__variant={v}__seed={seed}"
            if k not in tr:
                continue
            t = tr[k].item()
            if v == "nmpc_cbf":
                ax.plot(t["ref_xy"][:, 0], t["ref_xy"][:, 1], "--", color=A.MUTED, lw=1, label="reference path")
                for ox, oy, r in t["obstacles"]:
                    ax.add_patch(plt.Circle((ox, oy), r, color="#55544f", alpha=0.85))
            ax.plot(t["x"][:, 0], t["x"][:, 1], color=COLORS[v], lw=1.6,
                    label="tracking NMPC" if v == "nmpc_cbf" else "MPCC")
        ax.set_aspect("equal")
        ax.set_title(f"random spline, seed {seed}")
    axes[0].legend(fontsize=7)
    save(fig, "ext_pathfollow")


# ---------------------------------------------------------------- solvers
def solvers() -> None:
    d = pd.read_csv(RES / "solvers.csv")
    tr = np.load(RES / "traces" / "solvers.npz", allow_pickle=True)
    names = {"solver_ipopt": "IPOPT (interpreted, as in the main study)", "solver_ipopt_jit": "IPOPT + JIT-compiled C",
             "solver_rti_qpoases": "SQP-RTI, qpOASES", "solver_rti_osqp": "SQP-RTI, OSQP"}
    rows, md, cdf = [], [], {}
    for v, name in names.items():
        g = d[d.variant == v]
        st = np.concatenate([np.asarray(tr[k].item()["solve_time"], float) for k in tr.files if f"variant={v}__" in k])
        st = 1e3 * st[np.isfinite(st)]
        cdf[v] = np.sort(st)
        r = [name, f"{100 * g.success.mean():.0f}", f"{1e3 * g.rmse_pos.median():.1f}",
             f"{np.median(st):.1f}", f"{np.percentile(st, 95):.1f}", f"{np.percentile(st, 99):.1f}",
             f"{st.max():.0f}", f"{100 * np.mean(st > 100):.2f}"]
        rows.append(r)
        md.append(dict(zip(["solver", "success %", "RMSE median [mm]", "solve median [ms]", "p95", "p99", "max",
                            "> 100 ms [%]"], r)))
    _write("ext_solvers", "NMPC-CBF solver comparison (serial, idle laptop CPU), obstacle scenarios", pd.DataFrame(md),
           "Solvers for the same NMPC-CBF problem ($N=20$, two LiDAR-perceived obstacles), 10 random-spline and 10 "
           "point-to-point seeds, run serially on an otherwise idle laptop CPU. SQP-RTI takes one QP step per control "
           "period from the shifted previous solution (CasADi \\texttt{sqpmethod}, exact Hessian, regularised).",
           "tab:solvers", "lrrrrrrr",
           "solver & success [\\%] & RMSE [mm] & median [ms] & p95 & p99 & max & $>$\\SI{100}{ms} [\\%]", rows)
    fig, ax = plt.subplots(figsize=(4.6, 2.8))
    cols = {"solver_ipopt": A.COLORS["nmpc"], "solver_ipopt_jit": "#00a2b8", "solver_rti_qpoases": "#eb6834",
            "solver_rti_osqp": "#eda100"}
    for v, x in cdf.items():
        ax.plot(x, np.linspace(0, 1, len(x)), color=cols[v], label=names[v].split(" (")[0])
    ax.axvline(100, color="#e34948", lw=1)
    ax.set_xscale("log")
    ax.set_xlabel("solve time [ms]")
    ax.set_ylabel("empirical CDF")
    ax.legend(fontsize=7)
    save(fig, "ext_solvers")


STUDIES = {"adaptation": adaptation, "dynamic": dynamic, "pathfollow": pathfollow, "solvers": solvers}


def main():
    names = sys.argv[1:] or list(STUDIES)
    for n in names:
        if (RES / f"{n}.csv").exists():
            print(f"[{n}]")
            STUDIES[n]()
        else:
            print(f"[{n}] skipped: results/{n}.csv not found")


if __name__ == "__main__":
    main()
