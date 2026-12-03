# Running the controller on the TurtleBot 4s (`robot1`, `robot2`)

| Robot | Address | Namespace | ROS domain | Discovery server |
| --- | --- | --- | --- | --- |
| `robot1` | 172.18.43.182 | `/robot1` | 1 | id 2, port 11811 |
| `robot2` | 172.18.43.161 | `/robot2` | 1 | id 3, port 11811 |

Both are TurtleBot 4s whose drivers start at boot and publish under their namespace with Fast DDS,
using a **Fast DDS Discovery Server** on each robot (the TurtleBot 4 default setup). Their nodes only
announce themselves to that server, so the laptop must join it: `source experiments/tb4_env.sh robot1`
(or `robot2`) in every laptop terminal. Each robot has its own server, so a terminal set up for one
robot cannot see or command the other. Nothing is built on a robot: the only node that runs there is
the safety relay, copied over as one Python file. Everything else (LiDAR obstacle extraction, the
10 Hz controller, RViz, logging) runs on the laptop.

The hardware launch files default to `robot1` (`robot_model:=tb4 namespace:=robot1`); add
`namespace:=robot2` for the other robot. TurtleBot 4 limits used by the controller (approximate,
check against the robot): 0.306 m/s, 1.9 rad/s, 0.235 m wheel separation, 0.171 m footprint radius.
References keep the Burger's speed profile (about 0.18 m/s), so results stay comparable with the
simulation study.

## What runs where (shown for `<ns>` = robot1 or robot2)

| Machine | Runs | Topics |
| --- | --- | --- |
| TurtleBot 4 | its own drivers (boot) + `cmd_vel_relay.py` | publishes `/<ns>/odom`, `/<ns>/scan`, `/<ns>/tf`; relay forwards `/<ns>/cmd_vel_safe` -> `/<ns>/cmd_vel`, stops on 0.3 s silence or `/estop` |
| Laptop | `obstacle_extractor`, `tracking_controller`, RViz | reads `/<ns>/*`, publishes `/<ns>/cmd_vel_safe`, `/obstacles`, `/mpc/*` |

## One-time setup

**Laptop** (once): build the package in the space-free workspace, as in the README.

```bash
mkdir -p ~/ar521_ws/src
ln -sfn "$PWD/ros2_ws/src/tb3_mpc" ~/ar521_ws/src/tb3_mpc      # from the project root
cd ~/ar521_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```

**Robot** (once per code change to the relay): copy the relay, then check the command type
(`tb4_session.sh` does both). For `robot2` use 172.18.43.161 and `/robot2/cmd_vel`.

```bash
scp ros2_ws/src/tb3_mpc/tb3_mpc/nodes/cmd_vel_relay.py ubuntu@172.18.43.182:~/    # laptop, project root
ssh ubuntu@172.18.43.182 'bash -ic "ros2 topic info -v /robot1/cmd_vel"'           # expect geometry_msgs/msg/Twist
```

If it reports `TwistStamped`, add `-p out_stamped:=true` to the relay command below. Both robots
reported `Twist`.

## Every run

`experiments/tb4_session.sh robot1` (or `robot2`) opens the three terminals below with the commands
already in them, and asks for Enter before anything moves the robot. To do it by hand (shown for
`robot1`; for `robot2` swap the address and namespace):

1. **Robot terminal: start the relay first.**

    ```bash
    ssh -t ubuntu@172.18.43.182 'bash -ic "python3 ~/cmd_vel_relay.py --ros-args -p in_topic:=/robot1/cmd_vel_safe -p out_topic:=/robot1/cmd_vel"'
    ```

2. **Laptop terminal: environment and checks** (every new terminal, from the project root).

    ```bash
    source experiments/tb4_env.sh robot1   # domain 1, Fast DDS, joins robot1's discovery server
    ros2 topic list | grep robot1          # /robot1/odom, /robot1/scan, /robot1/tf must be there
    ```

    `tb4_env.sh` sets `ROS_DOMAIN_ID=1`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
    `ROS_LOCALHOST_ONLY=0` (your `~/.bashrc` sets it to 1), `ROS_DISCOVERY_SERVER` for that robot's
    server and a super-client profile written to `~/.ros/` (Fast DDS will not load one from a path with
    a space), then restarts the `ros2` daemon.

3. **E-stop terminal**, same environment, command typed and ready:

    ```bash
    ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
    ```

4. **Step test** (once per session; 0.15 m/s for 3 s, keep 1 m clear ahead). It prints
   `-> set delay_compensation:=...`.

    ```bash
    python3 experiments/hw_step_test.py --v 0.15 --duration 3 --ns robot1 --topic /robot1/cmd_vel_safe --out results/hardware/robot1/step_$(date +%Y%m%d_%H%M%S).csv
    ```

5. **Run.** Place the robot at the start of the trajectory (the reference is anchored at its pose
   when the run starts; the figure-8 with `a = 0.8` needs about 1.6 m x 0.8 m plus margin).

    ```bash
    ros2 launch tb3_mpc real.launch.py namespace:=robot1 controller:=nmpc \
        reference:='{"type": "figure8", "a": 0.8}' delay_compensation:=0.15 run_name:=robot1_fig8_nmpc_01
    ```

    Baseline with the safety filter: `controller:=smc safety_filter:=true`. Without obstacles:
    `use_obstacles:=false`.

Logs: `~/tb3_mpc_logs/real/<date>_<time>_<run_name>.csv` on the laptop, with a `.json` next to it holding
every setting of the run, the code version and the notes typed at launch (`notes:="..."`; the session
script and the dashboard ask for them).

After a session, document the runs:

```bash
python3 experiments/analyze_hardware.py robot1      # or robot2
```

This copies the new logs into `results/hardware/<robot>/`, updates the table and figures, and rewrites
[results/hardware/RUN_LOG.md](../results/hardware/RUN_LOG.md), which lists every run and step test.
Add what you saw (obstacles moved, odd behaviour) to `results/hardware/run_notes.yaml` under the log's
file name and run it again. Step tests are saved as `results/hardware/<robot>/step_<date>_<time>.csv`.

## Dashboard (browser): watch and drive runs from one page

Start the relay on the robot as above (the ROBOT window of `tb4_session.sh`; close its LAPTOP
window, or just don't start a run there), then on the laptop:

```bash
experiments/dashboard.sh robot1          # or robot2; sim for a headless Gazebo run; opens http://localhost:8765
```

| Area | What it shows / does |
|---|---|
| Header | battery, odom and scan rates, whether the relay on the robot is up, controller state |
| Map | top-down odom frame: reference (dashed), driven path, NMPC prediction, LiDAR scan, inflated obstacles; drag to pan, wheel to zoom, *fit* / *follow* |
| Plots | last 30 s of tracking error, solve time against the 80 ms cap (red dots: solver fallbacks), v and ω |
| Run | controller, reference preset or JSON, delay compensation, obstacles / CBF-QP filter / RViz; Start and Stop (Stop = Ctrl-C to the launch, so the controller sends a zero command); step test |
| E-STOP | big button or the space bar; publishes `/estop` (relay and controller latch it until the next run) |
| Past runs | this robot's logs with RMSE, max error, solve times and solver failures |

Runs are child processes of the dashboard: closing it (Ctrl-C) stops the run. The relay stays in its
own SSH window because it needs the robot password.

RViz (`rviz:=true`, or the RViz box in the dashboard) shows the same layers. To see the 3D TurtleBot 4
there instead of only the odometry arrow, install its meshes once:
`sudo apt install ros-humble-turtlebot4-description ros-humble-irobot-create-description`.

## TurtleBot 4 specifics handled in code

| Issue | Handling |
| --- | --- |
| Namespaced topics `/<ns>/...`, including `/<ns>/tf` | `namespace:=<ns>` remaps scan, odom, tf, tf_static for every laptop node, and puts the command on `/<ns>/cmd_vel_safe` |
| LiDAR mounted rotated relative to the base | controller reads the mount yaw from tf (`base_link` -> scan frame) for the forward proximity sector |
| LiDAR plate standoff posts appear in the scan | returns closer than 0.20 m are ignored (`self_filter_range`) |
| Larger body (0.34 m across) | obstacle inflation uses 0.171 m; proximity stop at 0.25 m |
| No `turtlebot3_bringup` on the robot | `robot.launch.py` no longer needs it (`bringup:=false` by default) |

## Stopping

- E-stop terminal: run the prepared command; the run ends.
- Ctrl-C in the laptop terminal: the relay sees no commands for 0.3 s and stops the robot.
- Ctrl-C in the robot terminal stops the relay (it sends a final zero).
- Physical: lift the robot or press its power button.

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| Laptop sees no `/<ns>/...` topics | `source experiments/tb4_env.sh <ns>` in that terminal (plain multicast discovery cannot see the robot); wait a few seconds and list again; `ping` the robot's address |
| Relay window shows "relay exited" | re-run the command it prints; on the robot, `pgrep -af cmd_vel_relay` shows whether it is running |
| Controller log: "no tf for the LiDAR mount yet" | `/<ns>/tf_static` not received; check `ros2 topic echo --once /<ns>/tf_static` |
| Robot does not move, relay running | wrong `out_topic` or message type; re-check `ros2 topic info -v /<ns>/cmd_vel` and that the relay's `in_topic` is `/<ns>/cmd_vel_safe`; robot must be undocked |
| Step test says "only N odometry messages" | environment not set in that terminal, or wrong `--ns` |
