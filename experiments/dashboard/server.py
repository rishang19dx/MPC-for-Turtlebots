#!/usr/bin/env python3
"""Robot dashboard: one browser page to watch and drive a hardware (or sim) run.

  experiments/dashboard.sh robot1        # or robot2 | sim ; opens http://localhost:8765

The page shows a live top-down map (reference, driven trail, NMPC prediction, LiDAR scan, extracted
obstacles), robot health (battery, odom/scan rates, relay, controller state), live plots (tracking
error, solve time vs the 80 ms cap, v and w), start/stop of a run with its settings, a step test,
past runs with their metrics, and a large E-STOP (also the space bar).

Runs are started as `ros2 launch tb3_mpc real.launch.py ...` (sim: sim.launch.py) child processes of
this server, so stopping the dashboard stops the run. The command relay still runs on the robot in its
own SSH terminal (it needs the robot password); the page shows whether it is up.

Run it with the robot's environment sourced (dashboard.sh does this), otherwise it sees no topics.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray
import tf2_ros

import uvicorn
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse
from starlette.routing import Route, WebSocketRoute
from starlette.websockets import WebSocket, WebSocketDisconnect

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "experiments"))
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "tb3_mpc"))

DIAG_FIELDS = ["t", "solve_ms", "success", "e_pos", "e_lat", "e_head", "v", "w",
               "v_raw", "w_raw", "n_obstacles", "min_clearance", "state"]
STATES = ["waiting", "running", "finished", "stopped_safety", "estop"]
ROBOTS = {"robot1": "172.18.43.182", "robot2": "172.18.43.161", "sim": None}


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Rate:
    """Messages per second over the last 2 s."""

    def __init__(self):
        self.t = deque(maxlen=200)

    def tick(self):
        self.t.append(time.monotonic())

    def hz(self) -> float:
        now = time.monotonic()
        recent = [x for x in self.t if now - x < 2.0]
        return len(recent) / 2.0


class DashNode(Node):
    def __init__(self, ns: str):
        super().__init__("dashboard")
        self.ns = ns
        p = f"/{ns}" if ns else ""
        self.lock = threading.Lock()
        self.pose = None              # x, y, yaw, v, w
        self.trail: list[list[float]] = []
        self.scan_xy: list[list[float]] = []
        self.scan_frame = ""
        self.tf_ok = False
        self.obstacles: list[list[float]] = []
        self.ref: list[list[float]] = []
        self.ref_ver = 0
        self.pred: list[list[float]] = []
        self.diag: dict = {}
        self.hist = deque(maxlen=900)   # 90 s at 10 Hz
        self.battery = None
        self.odom_rate, self.scan_rate, self.diag_rate = Rate(), Rate(), Rate()
        self.last_diag = 0.0
        self.last_scan = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, f"{p}/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, f"{p}/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(BatteryState, f"{p}/battery_state", self.on_battery, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, "/obstacles", self.on_obstacles, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PathMsg, "/mpc/reference_path", self.on_ref, latched)
        self.create_subscription(PathMsg, "/mpc/predicted_path", self.on_pred, 1)
        self.create_subscription(Float64MultiArray, "/mpc/diagnostics", self.on_diag, 10)
        self.estop_pub = self.create_publisher(Bool, "/estop", 10)
        self.relay_topic = f"{p}/cmd_vel_safe"

    # ------------------------------------------------------------------ callbacks
    def on_odom(self, m: Odometry):
        self.odom_rate.tick()
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        with self.lock:
            self.pose = [x, y, yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z]
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.01:
                self.trail.append([round(x, 3), round(y, 3)])
                if len(self.trail) > 6000:
                    self.trail = self.trail[::2]

    def on_scan(self, m: LaserScan):
        self.scan_rate.tick()
        now = time.monotonic()
        if now - self.last_scan < 0.15:   # draw at most ~7 Hz (sim publishes faster)
            return
        self.last_scan = now
        r = np.asarray(m.ranges, float)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.2)) & (r < min(m.range_max, 8.0))
        r, a = r[ok][::2], a[ok][::2]
        try:
            T = self.tf_buffer.lookup_transform("odom", m.header.frame_id, Time())
            tx, ty, yaw = T.transform.translation.x, T.transform.translation.y, yaw_of(T.transform.rotation)
            self.tf_ok = True
        except Exception:
            self.tf_ok = False
            return
        px, py = r * np.cos(a), r * np.sin(a)
        c, s = math.cos(yaw), math.sin(yaw)
        pts = np.column_stack([tx + c * px - s * py, ty + s * px + c * py]).round(3)
        with self.lock:
            self.scan_xy = pts.tolist()
            self.scan_frame = m.header.frame_id

    def on_battery(self, m: BatteryState):
        pct = m.percentage * 100 if m.percentage <= 1.0 else m.percentage
        with self.lock:
            self.battery = {"pct": round(pct, 1), "charging": m.power_supply_status == 1,
                            "voltage": round(m.voltage, 2)}

    def on_obstacles(self, m: Float32MultiArray):
        o = np.asarray(m.data, float).reshape(-1, 3)
        with self.lock:
            self.obstacles = o[np.abs(o[:, 0]) < 1e3].round(3).tolist()

    def on_ref(self, m: PathMsg):
        pts = [[round(q.pose.position.x, 3), round(q.pose.position.y, 3)] for q in m.poses]
        with self.lock:
            self.ref, self.ref_ver = pts[:: max(1, len(pts) // 1500)], self.ref_ver + 1

    def on_pred(self, m: PathMsg):
        with self.lock:
            self.pred = [[round(q.pose.position.x, 3), round(q.pose.position.y, 3)] for q in m.poses]

    def on_diag(self, m: Float64MultiArray):
        self.diag_rate.tick()
        d = dict(zip(DIAG_FIELDS, m.data))
        d["state"] = STATES[int(d.get("state", 0))] if 0 <= int(d.get("state", 0)) < len(STATES) else "?"
        with self.lock:
            self.diag = d
            self.last_diag = time.monotonic()
            self.hist.append([round(d["t"], 2), round(1e3 * d["e_pos"], 2), round(d["solve_ms"], 1),
                              round(d["v"], 3), round(d["w"], 3), int(d["success"])])

    # ------------------------------------------------------------------ actions
    def estop(self):
        for _ in range(3):
            self.estop_pub.publish(Bool(data=True))
            time.sleep(0.02)

    def reset_run(self):
        with self.lock:
            self.trail, self.pred, self.ref, self.diag = [], [], [], {}
            self.hist.clear()
            self.ref_ver += 1

    def snapshot(self, ref_ver_seen: int) -> dict:
        with self.lock:
            live = time.monotonic() - self.last_diag < 1.5
            out = {
                "pose": self.pose, "trail": self.trail[-3000:], "scan": self.scan_xy, "obstacles": self.obstacles,
                "pred": self.pred if live else [], "diag": self.diag, "controller_live": live,
                "hist": list(self.hist), "battery": self.battery, "tf_ok": self.tf_ok, "scan_frame": self.scan_frame,
                "rates": {"odom": self.odom_rate.hz(), "scan": self.scan_rate.hz(), "diag": self.diag_rate.hz()},
                "ref_ver": self.ref_ver,
            }
            if ref_ver_seen != self.ref_ver:
                out["ref"] = self.ref
        if self.ns:
            out["relay"] = self.count_subscribers(self.relay_topic) > 0
        return out


class Job:
    """One child process at a time (a run or a step test), killed with SIGINT like Ctrl-C."""

    def __init__(self):
        self.proc: subprocess.Popen | None = None
        self.kind = ""
        self.label = ""
        self.log = deque(maxlen=400)
        self.started = 0.0

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self, kind: str, label: str, cmd: list[str]):
        if self.running():
            raise RuntimeError(f"a {self.kind} is already running")
        self.log.clear()
        self.log.append("$ " + " ".join(cmd))
        self.kind, self.label, self.started = kind, label, time.time()
        self.proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1, start_new_session=True)
        threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()

    def _pump(self, proc):
        for line in proc.stdout:
            self.log.append(line.rstrip()[:300])
        self.log.append(f"[exited with code {proc.wait()}]")

    def stop(self, wait: float = 10.0):
        if not self.running():
            return
        pgid = os.getpgid(self.proc.pid)
        os.killpg(pgid, signal.SIGINT)
        try:
            self.proc.wait(wait)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGTERM)

    def status(self) -> dict:
        return {"running": self.running(), "kind": self.kind, "label": self.label,
                "elapsed": time.time() - self.started if self.running() else 0,
                "code": None if self.proc is None or self.running() else self.proc.returncode}


def make_app(node: DashNode, robot: str) -> Starlette:
    job = Job()
    sim = robot == "sim"
    log_dir = Path.home() / "tb3_mpc_logs" / ("sim" if sim else "real")
    metrics_cache: dict[str, dict] = {}

    async def index(_: Request):
        return FileResponse(HERE / "index.html", headers={"Cache-Control": "no-store"})

    async def info(_: Request):
        return JSONResponse({"robot": robot, "ip": ROBOTS.get(robot), "sim": sim, "log_dir": str(log_dir)})

    async def estop(_: Request):
        node.estop()
        return JSONResponse({"ok": True})

    async def start(req: Request):
        body = await req.json()
        ref = body.get("reference", '{"type": "figure8", "a": 0.8}')
        try:
            json.loads(ref)
        except ValueError:
            return JSONResponse({"error": "reference is not valid JSON"}, 400)
        ctrl = body.get("controller", "nmpc")
        if ctrl not in ("nmpc", "kanayama", "samson", "smc"):
            return JSONResponse({"error": f"unknown controller {ctrl}"}, 400)
        name = body.get("run_name") or f"{robot}_{json.loads(ref)['type']}_{ctrl}_{time.strftime('%H%M%S')}"
        b = lambda k, d: "true" if body.get(k, d) else "false"  # noqa: E731
        common = [f"controller:={ctrl}", f"reference:={ref}", f"safety_filter:={b('safety_filter', False)}",
                  f"use_obstacles:={b('use_obstacles', True)}", f"rviz:={b('rviz', False)}",
                  f"delay_compensation:={float(body.get('delay_compensation', 0.0 if sim else 0.15))}",
                  f"run_name:={name}"]
        if str(body.get("notes", "")).strip():   # an empty notes:= is rejected by ros2 launch
            common.append(f"notes:={str(body['notes']).strip()}")
        if sim:
            cmd = ["ros2", "launch", "tb3_mpc", "sim.launch.py", *common, f"gui:={b('gui', False)}",
                   f"obstacle_seed:={int(body.get('obstacle_seed', 3))}"]
        else:
            cmd = ["ros2", "launch", "tb3_mpc", "real.launch.py", f"namespace:={robot}", *common]
        node.reset_run()
        try:
            job.start("run", name, cmd)
        except RuntimeError as e:
            return JSONResponse({"error": str(e)}, 409)
        return JSONResponse({"ok": True, "run_name": name})

    async def step_test(_: Request):
        if sim:
            return JSONResponse({"error": "step test is for the real robot"}, 400)
        try:
            job.start("step test", "step test", [sys.executable, "experiments/hw_step_test.py", "--v", "0.15",
                                                 "--duration", "3", "--ns", robot, "--topic",
                                                 f"/{robot}/cmd_vel_safe", "--out",
                                                 f"results/hardware/{robot}/step_{time.strftime('%Y%m%d_%H%M%S')}.csv"])
        except RuntimeError as e:
            return JSONResponse({"error": str(e)}, 409)
        return JSONResponse({"ok": True})

    async def stop(_: Request):
        threading.Thread(target=job.stop, daemon=True).start()
        return JSONResponse({"ok": True})

    def runs_sync():
        from analyze_hardware import TRANSIENT, run_metrics  # noqa: F401
        import pandas as pd
        from tb3_mpc.core.references import make_reference
        t_ref = make_reference({"type": "figure8", "a": 0.8}).duration
        prefixes = ("sim",) if sim else (f"{robot}_",) + (("tb4_",) if robot == "robot1" else ())
        rows = []
        for f in sorted(log_dir.glob("*.csv"), reverse=True)[:25]:
            parts = f.stem.split("_", 2)
            if len(parts) < 3 or (not sim and not parts[2].startswith(prefixes)):
                continue
            key = f"{f.name}:{f.stat().st_mtime}"
            if key not in metrics_cache:
                try:
                    d = pd.read_csv(f)
                    m = run_metrics(d, t_ref if "fig" in f.name else float(d.t.max())) if len(d) > 60 else {}
                except Exception:
                    m = {}
                metrics_cache[key] = {k: (None if isinstance(v, float) and not math.isfinite(v) else round(v, 2))
                                      for k, v in m.items()}
            rows.append({"file": f.name, "date": f"{parts[0][6:8]}/{parts[0][4:6]} {parts[1][:2]}:{parts[1][2:4]}",
                         "name": parts[2], **metrics_cache[key]})
        return rows

    async def runs(_: Request):
        import asyncio
        return JSONResponse(_clean(await asyncio.to_thread(runs_sync)))

    async def ws(sock: WebSocket):
        import asyncio
        await sock.accept()
        seen = -1
        try:
            while True:
                snap = node.snapshot(seen)
                seen = snap["ref_ver"]
                snap["job"] = job.status()
                snap["log"] = list(job.log)[-60:]
                await sock.send_text(json.dumps(_clean(snap), separators=(",", ":")))
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, RuntimeError):
            pass

    @contextlib.asynccontextmanager
    async def lifespan(_):
        yield
        job.stop(wait=5.0)   # stopping the dashboard stops the run (Ctrl-C to its launch)

    return Starlette(routes=[
        Route("/", index), Route("/api/info", info), Route("/api/runs", runs),
        Route("/api/estop", estop, methods=["POST"]), Route("/api/start", start, methods=["POST"]),
        Route("/api/stop", stop, methods=["POST"]), Route("/api/step_test", step_test, methods=["POST"]),
        WebSocketRoute("/ws", ws)], lifespan=lifespan)


def _clean(o):
    """JSON has no NaN/inf: map them to null."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("robot", nargs="?", default="robot1", choices=list(ROBOTS))
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    ns = "" if a.robot == "sim" else a.robot
    ros_args = ["--ros-args", "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"] if ns else []
    rclpy.init(args=["dashboard", *ros_args])
    node = DashNode(ns)
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(f"dashboard for {a.robot}: http://localhost:{a.port}", flush=True)
    try:
        uvicorn.run(make_app(node, a.robot), host="127.0.0.1", port=a.port, log_level="warning")
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
