#!/usr/bin/env python3
"""Tier-2 confirmation: replay benchmark scenarios in headless Gazebo.

Each task rebuilds the *same* scenario as the kinematic benchmark (same seed ->
same reference, initial offset and obstacles), launches sim.launch.py with
``evaluate:=true`` (ground-truth pose logged next to odometry, LiDAR detection
accuracy logged by the extractor) and waits for the controller to finish.
Runs execute in parallel, each with its own Gazebo master port and ROS domain.
Already-finished runs are skipped, so the batch can be resumed.

  python3 experiments/gazebo_batch.py --seeds 10 --workers 4
  python3 experiments/gazebo_batch.py --suite obstacles --seeds 10
Then: python3 experiments/analyze_gazebo.py
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "tb3_mpc"))

from tb3_mpc.core.scenarios import make_scenario  # noqa: E402

OUT = ROOT / "results" / "gazebo_batch"
WS = Path(os.environ.get("TB3_WS", Path.home() / "ar521_ws"))
# variant -> (controller, safety_filter); naming matches results/*.csv of the kinematic benchmark
VARIANTS = {
    "nmpc": ("nmpc", False), "kanayama": ("kanayama", False), "samson": ("samson", False), "smc": ("smc", False),
    "nmpc_cbf": ("nmpc", False), "kanayama_cbfqp": ("kanayama", True), "samson_cbfqp": ("samson", True),
    "smc_cbfqp": ("smc", True),
}


def ref_spec(sc) -> dict:
    r = sc["ref"]
    if sc["family"] == "random_spline":
        return {"type": "random_spline", "seed": int(sc["seed"])}
    if sc["family"] == "point_to_point":
        return {"type": "point_to_point", "start": r.meta["start"], "goal": r.meta["goal"]}
    return {"type": sc["family"]}


def tasks(suite: str, seeds: int) -> list[dict]:
    T = []
    if suite in ("tracking", "all"):
        for fam in ["figure8", "random_spline", "point_to_point"]:
            for s in range(seeds):
                for v in ["nmpc", "kanayama", "samson", "smc"]:
                    T.append({"suite": "tracking", "family": fam, "seed": s, "variant": v, "n_obstacles": 0})
    if suite in ("obstacles", "all"):
        for s in range(seeds):
            for v in ["nmpc_cbf", "kanayama_cbfqp", "samson_cbfqp", "smc_cbfqp"]:
                T.append({"suite": "obstacles", "family": "random_spline", "seed": s, "variant": v, "n_obstacles": 2})
    for t in T:
        t["run_name"] = f"{t['suite']}__{t['family']}__{t['seed']}__{t['variant']}"
    return T


def done(run_name: str) -> bool:
    return (OUT / f"{run_name}.json").exists()


def run(task: dict, slot: int) -> dict:
    sc = make_scenario(task["family"], task["seed"], n_obstacles=task["n_obstacles"])
    ctrl, sf = VARIANTS[task["variant"]]
    use_obs = task["n_obstacles"] > 0
    obstacles = ",".join(f"{v:.4f}" for v in sc["obstacles"].ravel()) if use_obs else ""
    off = ",".join(f"{v:.4f}" for v in sc["offset"])
    args = [
        "gui:=false", "rviz:=false", "exit_on_finish:=true", "evaluate:=true",
        f"controller:={ctrl}", f"safety_filter:={str(sf).lower()}",
        f"reference:={json.dumps(ref_spec(sc))}", f"ref_offset:={off}",
        f"use_obstacles:={str(use_obs).lower()}",
        f"log_dir:={OUT}", f"run_name:={task['run_name']}",
    ] + ([f"obstacles:={obstacles}"] if use_obs else [])  # ros2 launch rejects empty values
    cmd = ("source /opt/ros/humble/setup.bash && source {ws}/install/setup.bash && "
           "source /usr/share/gazebo/setup.sh && exec ros2 launch tb3_mpc sim.launch.py {args}").format(
        ws=WS, args=" ".join(f"'{a}'" for a in args))
    env = dict(os.environ, GAZEBO_MASTER_URI=f"http://localhost:{11500 + slot}", ROS_DOMAIN_ID=str(60 + slot))
    timeout = sc["ref"].duration + 90
    tic = time.time()
    with open(OUT / f"{task['run_name']}.log", "w") as log:
        try:
            proc = subprocess.run(["bash", "-c", cmd], env=env, stdout=log, stderr=subprocess.STDOUT,
                                  timeout=timeout, start_new_session=True)
            status = "ok" if proc.returncode == 0 else f"exit {proc.returncode}"
        except subprocess.TimeoutExpired:
            status = "timeout"
            subprocess.run(["pkill", "-INT", "-f", f"run_name:={task['run_name']}"])
            time.sleep(3)
            subprocess.run(["pkill", "-KILL", "-f", f"http://localhost:{11500 + slot}"])
    csvs = sorted(OUT.glob(f"*_{task['run_name']}.csv"))
    meta = {**task, "status": status, "wall_s": round(time.time() - tic, 1), "csv": csvs[-1].name if csvs else None,
            "lidar_csv": f"{task['run_name']}_lidar.csv" if use_obs else None,
            "offset": sc["offset"].tolist(), "obstacles": sc["obstacles"].tolist(),
            "ref_duration": sc["ref"].duration, "end_pose": sc["ref"].end_pose.tolist()}
    if csvs and status in ("ok", "exit 0"):
        (OUT / f"{task['run_name']}.json").write_text(json.dumps(meta))
    return meta


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--suite", default="all", choices=["tracking", "obstacles", "all"])
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    todo = [t for t in tasks(args.suite, args.seeds) if not done(t["run_name"])]
    print(f"{len(todo)} Gazebo runs to do on {args.workers} parallel slots", flush=True)
    slots = list(range(args.workers))
    tic = time.time()
    with ThreadPoolExecutor(args.workers) as pool:
        futs = {}
        it = iter(todo)
        for s in slots:
            t = next(it, None)
            if t:
                futs[pool.submit(run, t, s)] = s
        n = 0
        while futs:
            for f in as_completed(list(futs)):
                s = futs.pop(f)
                m = f.result()
                n += 1
                print(f"[{n}/{len(todo)}] {m['run_name']}: {m['status']} ({m['wall_s']}s, "
                      f"elapsed {time.time() - tic:.0f}s)", flush=True)
                t = next(it, None)
                if t:
                    futs[pool.submit(run, t, s)] = s
                break


if __name__ == "__main__":
    main()
