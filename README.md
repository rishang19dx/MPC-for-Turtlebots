# NMPC trajectory tracking with obstacle avoidance — TurtleBot3 / TurtleBot 4

AR-521 *Control for Robotic Systems* end-semester project.

A nonlinear model predictive controller (CasADi + IPOPT, multiple shooting) tracks
reference trajectories for a differential-drive robot. It avoids LiDAR-detected obstacles
using control-barrier-function (CBF) constraints. The same code runs in a fast
Python simulator for Monte Carlo statistics, in Gazebo (TurtleBot3 Burger), and on a
real TurtleBot 4 over ROS 2. It
is benchmarked against three classical tracking controllers (Kanayama,
Samson/backstepping, sliding mode), all held to the same fairness rules.

| | |
|---|---|
| Robot | TurtleBot3 Burger in simulation (v ≤ 0.22 m/s, ω ≤ 2.84 rad/s, wheel limit \|v\| + 0.08\|ω\| ≤ 0.22) · TurtleBot 4 on hardware (v ≤ 0.306 m/s, ω ≤ 1.9 rad/s) |
| Stack | Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic 11 · Python 3.10 · CasADi ≥ 3.6 |
| Controllers | NMPC (none / DC / CBF / potential-field obstacle arms) · Kanayama · Samson ≡ kinematic backstepping · kinematic SMC · CBF-QP safety filter for baselines |
| Sensing | `/odom` (encoders + IMU heading) for state feedback · `/scan` → segmented circles → `/obstacles` |

## Demo

| Gazebo: NMPC-CBF, figure-8 with two obstacles (2× speed) | Gazebo: SMC + CBF-QP filter, same scenario (2× speed) |
|:---:|:---:|
| ![NMPC in Gazebo](media/gazebo_nmpc_figure8.gif) | ![SMC+CBF-QP in Gazebo](media/gazebo_smc_cbfqp_figure8.gif) |

| NMPC-CBF: predicted horizon and LiDAR-perceived (inflated) obstacles (3× speed) |
|:---:|
| ![NMPC horizon](media/nmpc_horizon.gif) |

| Same scenario, same LiDAR, same limits: NMPC vs baselines + CBF-QP filter (3× speed) |
|:---:|
| ![Obstacle comparison](media/obstacle_compare.gif) |

| 300 ms input delay: NMPC with/without delay compensation vs baselines (3× speed) |
|:---:|
| ![Delay comparison](media/delay_compare.gif) |

"Long-exposure" composites of the two Gazebo runs (`experiments/trail_still.sh`):

| NMPC-CBF completes the figure-8 around both obstacles | SMC + CBF-QP stalls, cuts across, then stops at the second obstacle |
|:---:|:---:|
| ![NMPC trail](media/gazebo_nmpc_figure8.png) | ![SMC trail](media/gazebo_smc_cbfqp_figure8.png) |

Full-resolution MP4s are in [media/](media/). The Gazebo clips are regenerated
by `experiments/record_gazebo.sh` and the plots by `experiments/make_animations.py`.

## Results at a glance

These come from the kinematic simulator, with 30 paired seeds per cell. Full
tables are in [results/tables/](results/tables/) and figures in
[results/figures/](results/figures/).

| Question | Finding |
|---|---|
| Obstacle avoidance | **NMPC (CBF, DC or PF constraints): 100% success, 0 collisions** in 60 LiDAR-perceived scenarios. The baselines behind a CBF-QP filter never collide either, but they **stall short of the goal in 40–100%** of runs (97–100% of point-to-point, 40–63% of random-spline scenarios). |
| Obstacle-free tracking | NMPC is significantly best (paired Wilcoxon test, Holm-corrected) on references with varying curvature or stops: Lissajous, random splines and point-to-point. Kanayama wins on the circle and SMC on the figure-8. Every controller is accurate to well under 1 mm. |
| Input delay | Delay is the dominant failure mode for every controller. **NMPC with delay compensation stays at 0.2 mm RMSE up to 400 ms**, while everything else degrades by about 1000×. |
| Model mismatch and noise | NMPC degrades *faster* than the classical laws under asymmetric wheel-radius error and pose noise. SMC is the most robust to wheel asymmetry. |
| Computation | Warm-started IPOPT at N = 20 with obstacle constraints takes 10 ms median and 21 ms p99, with **0 missed 100 ms deadlines**. |
| CBF γ ablation | Smaller γ keeps a larger margin. At γ = 1 the CBF reduces to the distance constraint, as theory predicts. |
| Gazebo (full ROS 2 stack) | Same seeds, 10 random-spline obstacle runs per controller: **NMPC-CBF 9/10, baselines + CBF-QP 5–7/10, 0 collisions**. The one NMPC failure was the solver hitting its 80 ms cap under CPU load from 4 parallel Gazebo instances. Obstacle-free, odometry drift (1–13 mm) swamps the sub-mm differences, so the tracking ranking does not transfer. LiDAR extraction: 97.5% detection, 1.7 cm median centre error. |
| *Extension:* wheel-scale adaptation | Online RLS on the wheel scales fixes the NMPC's weak spot: at 5% wheel asymmetry RMSE drops **6.59 → 0.19 mm** (SMC: 0.79 mm); nominal unchanged; 2–3% worse under pose noise. Simulation only (true-pose feedback). |
| *Extension:* moving obstacles | Obstacles crossing the path at 10–15 cm/s, LiDAR + constant-velocity tracker for all arms: **NMPC with obstacle prediction 97% success vs 43% with the static assumption** (57% collisions); velocity-aware baselines 67–87%. At 5–10 cm/s prediction does not change success (90 vs 93%). |
| *Extension:* path following (MPCC) | Negative result: tuned with the same budget, MPCC reaches the goal less often (93% / 67% vs 100%) and follows the path more loosely than the tracking NMPC, whose chord-cutting is confined to the detour (0.4 mm path error away from obstacles). |
| Hardware (TurtleBot 4, robot1) | 5 figure-8 laps, NMPC-CBF in a cluttered room, errors vs odometry (no ground truth): two clean laps at **4.3 and 5.6 mm RMSE** (the second with unexplained 56 ms median solves). The other three show real failure modes: a late obstacle detour, unexplained weaving, and the solver stuck at its 80 ms cap until the fallback brake stopped the robot (the Gazebo failure, reproduced). A demonstration, not an accuracy result. Every run is documented in [results/hardware/RUN_LOG.md](results/hardware/RUN_LOG.md). |
| *Extension:* solvers | Same NMPC-CBF problem, serial: **IPOPT + JIT-compiled C is ~13% faster** (median 5.4 → 4.7 ms, p99 12.9 → 11.1 ms) with identical results. SQP-RTI with generic QP solvers (qpOASES, OSQP) was slower and reached the goal in only 55–60% of runs. |

![TurtleBot 4 laps](results/figures/hardware_robot1_paths.png)

*robot1 laps: reference (dashed) vs driven path from odometry; red = solver fallback brake. Table: [results/tables/hardware_robot1.md](results/tables/hardware_robot1.md); every run with settings and notes: [results/hardware/RUN_LOG.md](results/hardware/RUN_LOG.md).*

## Repository layout

```
EndSemProject/
├── PLAN.md                     intent, architecture, 14-day schedule, hardware checklist
├── docs/hardware_tb4.md        step-by-step TurtleBot 4 hardware guide
├── reports/                    design research report (sources for every decision)
├── research_notes/             raw research notes behind the report
├── ros2_ws/src/tb3_mpc/        ROS 2 ament_python package
│   ├── tb3_mpc/core/           ROS-free, unit-tested core
│   │   ├── model.py              unicycle, RK4, saturation (box + wheel diamond + rate)
│   │   ├── references.py         flatness-based references: circle, figure-8, sinusoid,
│   │   │                         Lissajous, random splines, point-to-point
│   │   ├── controllers.py        Kanayama, Samson/backstepping, kinematic SMC
│   │   ├── nmpc.py               NMPC (multiple shooting, IPOPT, warm start, fallback;
│   │   │                         options: wheel-scale adaptation, obstacle prediction, SQP-RTI, JIT)
│   │   ├── adaptation.py         online wheel-scale RLS (extension)
│   │   ├── mpcc.py               model predictive contouring control / path following (extension)
│   │   ├── safety_filter.py      CBF-QP filter (qrqp) for the baselines, moving-obstacle aware
│   │   ├── lidar.py              scan → adaptive-breakpoint segments → circle fits; velocity tracker
│   │   ├── scenarios.py          seeded scenarios + SE(2) frame helpers
│   │   ├── simulator.py          kinematic plant with delay / lag / wheel error / noise
│   │   └── metrics.py            tracking, effort, constraint, safety, compute metrics
│   ├── tb3_mpc/nodes/          thin rclpy nodes
│   │   ├── tracking_controller.py   10 Hz control loop, watchdogs, delay compensation, CSV log
│   │   ├── obstacle_extractor.py    /scan → /obstacles (odom frame, tf2 at scan stamp)
│   │   ├── cmd_vel_relay.py         on-robot timeout relay (runs on the Pi)
│   │   └── obstacle_spawner.py      Gazebo cylinders for a scenario + ground truth
│   ├── launch/                 sim / real (laptop) / robot (Pi)
│   ├── config/tb3_mpc.yaml     all parameters (frozen tuned gains)
│   ├── rviz/tb3_mpc.rviz
│   └── test/                   test_core.py (29) + test_extensions.py (10) unit + closed-loop tests
├── experiments/
│   ├── tune_controllers.py     equal-budget gain tuning on held-out seeds
│   ├── run_benchmark.py        paired Monte Carlo suites (multiprocess)
│   ├── analyze.py              tables, Wilcoxon/Holm stats, report figures
│   ├── tune_adaptation.py      held-out tuning of the wheel-scale RLS (extension)
│   ├── tune_mpcc.py            held-out, equal-budget tuning of MPCC (extension)
│   ├── analyze_extensions.py   tables/figures for the extension studies
│   ├── gazebo_batch.py         headless Gazebo replay of benchmark seeds (parallel)
│   ├── analyze_gazebo.py       Gazebo vs kinematic tables, LiDAR accuracy
│   ├── hw_step_test.py         hardware step test: dead time, lag, sensor rates
│   ├── tb4_env.sh              laptop env for a TurtleBot 4 (Fast DDS discovery server)
│   ├── tb4_session.sh          opens the robot-relay / controller / e-stop terminals
│   ├── analyze_hardware.py     hardware-run table and figures from the controller logs
│   ├── dashboard.sh, dashboard/  browser dashboard for hardware and sim runs
│   ├── make_animations.py      data-driven MP4/GIF animations
│   ├── record_gazebo.sh        Gazebo scene-camera recording -> MP4/GIF
│   └── trail_still.sh          long-exposure still from a recording
├── media/                      demo GIFs and MP4s
├── report/                     LaTeX report (main.tex, refs.bib, tables/, figures/)
└── results/                    generated CSVs, traces, tables, figures
```

## Setup

```bash
sudo apt install ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-description   # if missing
pip install --user "casadi>=3.6" pandas scipy matplotlib tabulate pytest
```

**Build.** colcon's generated setup scripts break on paths that contain spaces
(this project lives under `.../Aug26-7th Sem/...`). Build in a space-free
workspace that symlinks the package:

```bash
mkdir -p ~/ar521_ws/src
ln -sfn "$PWD/ros2_ws/src/tb3_mpc" ~/ar521_ws/src/tb3_mpc
cd ~/ar521_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
```

## Tests

```bash
cd ros2_ws/src/tb3_mpc && python3 -m pytest test/ -q     # ~35 s
```

## Tier 1 — Monte Carlo in the kinematic simulator

```bash
python3 experiments/tune_controllers.py --seeds 8 --workers 12      # freezes results/tuned_gains.json
python3 experiments/run_benchmark.py --suite all --seeds 30 --workers 12
python3 experiments/analyze.py                                      # results/tables, results/figures
```

Each controller gets the same seed, which fixes the reference, initial offset,
noise and obstacles. The suites are `tracking`, `robustness` (delay, noise,
wheel mismatch, offsets), `obstacles`, `horizon`, `gamma` (DC vs CBF γ vs PF)
and `timing` (run serially so solve times are honest).

Extension studies (new CSVs; the main study's results are untouched):

```bash
python3 experiments/tune_adaptation.py                               # -> results/tuned_adaptation.json
python3 experiments/tune_mpcc.py                                     # -> results/tuned_mpcc.json
python3 experiments/run_benchmark.py --suite adaptation --seeds 30 --workers 12
python3 experiments/run_benchmark.py --suite dynamic    --seeds 30 --workers 12
python3 experiments/run_benchmark.py --suite pathfollow --seeds 30 --workers 12
python3 experiments/run_benchmark.py --suite solvers    --seeds 10   # serial, on an idle machine
python3 experiments/analyze_extensions.py
```

## Tier 2 — Gazebo

```bash
ros2 launch tb3_mpc sim.launch.py controller:=nmpc \
    reference:='{"type": "figure8"}' ref_offset:='0.15,-0.1,0.3' obstacle_seed:=3
# baselines with the CBF-QP safety filter:
ros2 launch tb3_mpc sim.launch.py controller:=smc safety_filter:=true obstacle_seed:=3
# batch / headless:
ros2 launch tb3_mpc sim.launch.py gui:=false rviz:=false exit_on_finish:=true run_name:=fig8_nmpc
```

The launch file patches the stock Burger model at start-up:

- `/odom` comes from the wheel encoders, so it drifts like the real robot.
- A p3d plugin publishes the true pose on `/ground_truth`.

Logs are written to `~/tb3_mpc_logs/sim/*.csv`.

Reference specs (JSON) are `circle`, `figure8`, `sinusoid`, `lissajous`,
`random_spline` (with `"seed"`), and `point_to_point` (with `"start"` and
`"goal"`, given in the reference frame). `ref_offset` sets where the robot
starts relative to the start of the reference.

## Tier 3 — Real robot

On the robot (Pi), start this **first**:

```bash
export TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02 ROS_DOMAIN_ID=<unique>
ros2 topic info -v /cmd_vel                       # Twist or TwistStamped?
ros2 launch tb3_mpc robot.launch.py bringup:=true out_topic:=/cmd_vel out_stamped:=false
```

Then on the laptop (Burger: un-namespaced topics, so override the TurtleBot 4 defaults; step test with `--ns ''`):

```bash
ros2 launch tb3_mpc real.launch.py robot_model:=burger namespace:= controller:=nmpc reference:='{"type": "figure8", "a": 0.8}'
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"     # emergency stop
```

TurtleBot 4 (`robot1` at 172.18.43.182, `robot2` at 172.18.43.161): the hardware launch files default to `robot1`. Step-by-step guide: [docs/hardware_tb4.md](docs/hardware_tb4.md). In short:

```bash
experiments/tb4_session.sh robot1            # or robot2; opens relay, controller and E-STOP terminals
python3 experiments/analyze_hardware.py robot1   # after the runs: table + figures in results/
experiments/dashboard.sh robot1              # browser dashboard: live map, health, plots, start/stop, E-STOP
```

Work through the hardware checklist in [PLAN.md](PLAN.md) before the first run:
chrony, multicast, the `cmd_vel` message type, the latency step test and the
relay timeout test.

## Design notes (for the report and viva)

- **Model.** The state is (x, y, θ) and the input is (v, ω). The plan is discretized with RK4 at Δt = 0.1 s over N = 20 steps (2 s look-ahead).
- **Cost.**
  - Position error is weighted directly.
  - Heading error uses 2(1 − cos Δθ), which avoids angle wrap-around.
  - The penalty is on u − u_ref, so the controller doesn't fight the feedforward.
  - A Δu term keeps commands smooth.
  - A terminal cost of 10Q is included. There is no terminal set; the report should state this gap from the Gu & Hu stability theory.
- **Constraints.**
  - Box limits on v and ω.
  - The wheel-speed diamond |v| + 0.08|ω| ≤ 0.22, which is the limit that actually binds.
  - Rate limits.
  - Obstacles as discrete-time CBF constraints h(x_{k+1}) ≥ (1−γ)h(x_k) − s, evaluated at a look-ahead point so heading enters h. The slack s has an exact L1 penalty.
- **Solver.**
  - CasADi `nlpsol`/IPOPT, with the problem built once.
  - Obstacles are a fixed-size parameter block, filled with far-away dummies when unused.
  - Each solve warm-starts from the shifted previous solution and its duals.
  - A wall-time cap and fallback (previous plan, then brake) handle failed solves.
- **Fairness.**
  - Every controller goes through the same saturation, rate, state estimate and tuning budget.
  - In obstacle runs, baselines get the same CBF constraint as a QP filter.
  - Kinematic backstepping and the Samson law are the same controller, so they count as one baseline.
