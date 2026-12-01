# Running the controller on the TurtleBot 4 (`robot1`)

The robot is a TurtleBot 4 at **172.18.43.182** (`ssh ubuntu@172.18.43.182`). Its drivers start at
boot and publish under `/robot1` on `ROS_DOMAIN_ID=1` with Fast DDS, using a **Fast DDS Discovery
Server** that runs on the robot (`fastdds discovery -i 2 -p 11811`, the TurtleBot 4 default setup).
Its nodes only announce themselves to that server, so the laptop must join it as well:
`source experiments/tb4_env.sh` in every laptop terminal (below). Nothing is built on the robot:
the only node that runs there is the safety relay, copied over as one Python file. Everything else
(LiDAR obstacle extraction, the 10 Hz controller, RViz, logging) runs on the laptop.

The hardware launch files default to this robot (`robot_model:=tb4 namespace:=robot1`). TurtleBot 4
limits used by the controller (approximate, check against the robot): 0.306 m/s, 1.9 rad/s, 0.235 m
wheel separation, 0.171 m footprint radius. References keep the Burger's speed profile (about
0.18 m/s), so results stay comparable with the simulation study.

## What runs where

| Machine | Runs | Topics |
| --- | --- | --- |
| TurtleBot 4 (172.18.43.182) | its own drivers (boot) + `cmd_vel_relay.py` | publishes `/robot1/odom`, `/robot1/scan`, `/robot1/tf`; relay forwards `/cmd_vel_safe` -> `/robot1/cmd_vel`, stops on 0.3 s silence or `/estop` |
| Laptop | `obstacle_extractor`, `tracking_controller`, RViz | reads `/robot1/*`, publishes `/cmd_vel_safe`, `/obstacles`, `/mpc/*` |

## One-time setup

**Laptop** (once): build the package in the space-free workspace, as in the README.

```bash
mkdir -p ~/ar521_ws/src
ln -sfn "$PWD/ros2_ws/src/tb3_mpc" ~/ar521_ws/src/tb3_mpc      # from the project root
cd ~/ar521_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install
```

**Robot** (once per code change to the relay): copy the relay, then check the command type.

```bash
scp ros2_ws/src/tb3_mpc/tb3_mpc/nodes/cmd_vel_relay.py ubuntu@172.18.43.182:~/    # laptop, project root
ssh ubuntu@172.18.43.182 'ros2 topic info -v /robot1/cmd_vel'                      # expect geometry_msgs/msg/Twist
```

If it reports `TwistStamped`, add `-p out_stamped:=true` to the relay command below.

## Every run

`experiments/tb4_session.sh` opens the three terminals below with the commands already in them,
and asks for Enter before anything moves the robot. To do it by hand:

1. **Robot terminal: start the relay first.**

    ```bash
    ssh -t ubuntu@172.18.43.182 'bash -ic "python3 ~/cmd_vel_relay.py --ros-args -p out_topic:=/robot1/cmd_vel"'
    ```

2. **Laptop terminal: environment and checks** (every new terminal, from the project root).

    ```bash
    source experiments/tb4_env.sh          # domain 1, Fast DDS, joins the robot's discovery server
    ros2 topic list | grep robot1          # /robot1/odom, /robot1/scan, /robot1/tf must be there
    ```

    `tb4_env.sh` sets `ROS_DOMAIN_ID=1`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`,
    `ROS_LOCALHOST_ONLY=0` (your `~/.bashrc` sets it to 1), `ROS_DISCOVERY_SERVER=";;172.18.43.182:11811;"`
    and a super-client profile (`config/fastdds_super_client_robot1.xml`, copied to `~/.ros/` because
    Fast DDS will not load it from a path with a space), then restarts the `ros2` daemon.

3. **E-stop terminal**, same environment, command typed and ready:

    ```bash
    ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
    ```

4. **Step test** (once per session; 0.15 m/s for 3 s, keep 1 m clear ahead). It prints
   `-> set delay_compensation:=...`.

    ```bash
    python3 experiments/hw_step_test.py --v 0.15 --duration 3 --out results/step_test_tb4.csv
    ```

5. **Run.** Place the robot at the start of the trajectory (the reference is anchored at its pose
   when the run starts; the figure-8 with `a = 0.8` needs about 1.6 m x 0.8 m plus margin).

    ```bash
    ros2 launch tb3_mpc real.launch.py controller:=nmpc \
        reference:='{"type": "figure8", "a": 0.8}' delay_compensation:=0.15 run_name:=tb4_fig8_nmpc_01
    ```

    Baseline with the safety filter: `controller:=smc safety_filter:=true`. Without obstacles:
    `use_obstacles:=false`.

Logs: `~/tb3_mpc_logs/real/<date>_<time>_<run_name>.csv` on the laptop.

## TurtleBot 4 specifics handled in code

| Issue | Handling |
| --- | --- |
| Namespaced topics `/robot1/...`, including `/robot1/tf` | `namespace:=robot1` remaps scan, odom, tf, tf_static for every laptop node |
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
| Laptop sees no `/robot1/...` topics | `source experiments/tb4_env.sh` in that terminal (plain multicast discovery cannot see the robot); wait a few seconds and list again; `ping 172.18.43.182` |
| Relay window shows "relay exited" | re-run the command it prints; on the robot, `pgrep -af cmd_vel_relay` shows whether it is running |
| Controller log: "no tf for the LiDAR mount yet" | `/robot1/tf_static` not received; check `ros2 topic echo --once /robot1/tf_static` |
| Robot does not move, relay running | wrong `out_topic` or message type; re-check `ros2 topic info -v /robot1/cmd_vel`; robot must be undocked |
| Step test says "only N odometry messages" | environment not set in that terminal, or wrong `--ns` |
