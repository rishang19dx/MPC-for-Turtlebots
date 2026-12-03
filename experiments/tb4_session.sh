#!/usr/bin/env bash
# Open the three terminals of a TurtleBot 4 hardware session. See docs/hardware_tb4.md.
#   1. ROBOT  : copy the relay to the robot, check <ns>/cmd_vel, start the relay (asks for the SSH password once)
#   2. LAPTOP : environment + topic checks, then the step test and the run, each only after you press Enter
#   3. E-STOP : press Enter to stop the run
# Usage (project root):  experiments/tb4_session.sh [robot1|robot2] [run_name]
set -euo pipefail

NS="${1:-robot1}"
case "$NS" in
  robot1) IP=172.18.43.182 ;;
  robot2) IP=172.18.43.161 ;;
  *) echo "usage: $0 [robot1|robot2] [run_name]"; exit 1 ;;
esac
ROBOT=ubuntu@$IP
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUN="${2:-${NS}_fig8_nmpc_$(date +%H%M%S)}"
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/tb4-ssh-%r@%h -o ControlPersist=15m"
ENV="cd '$ROOT'; source experiments/tb4_env.sh $NS"
# VS Code installed as a snap leaks its own GTK/GSettings paths into its terminal, and gnome-terminal
# then fails to open (exit 251, "schema ... does not contain a key named 'antialiasing'"). Clear them.
gnome-terminal() {
  env -u GTK_PATH -u GTK_EXE_PREFIX -u GIO_MODULE_DIR -u GSETTINGS_SCHEMA_DIR -u GTK_IM_MODULE_FILE \
    XDG_DATA_DIRS="${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-$XDG_DATA_DIRS}" gnome-terminal "$@"
}
RELAY="python3 ~/cmd_vel_relay.py --ros-args -p in_topic:=/$NS/cmd_vel_safe -p out_topic:=/$NS/cmd_vel"

gnome-terminal --title="ROBOT relay ($NS, $IP)" -- bash -c "
echo '== copying the relay to $NS (SSH password once) =='
scp $SSH_OPTS '$ROOT/ros2_ws/src/tb3_mpc/tb3_mpc/nodes/cmd_vel_relay.py' $ROBOT:~/ || { echo 'copy failed'; exec bash; }
echo '== /$NS/cmd_vel on the robot (expect geometry_msgs/msg/Twist) =='
ssh $SSH_OPTS $ROBOT 'bash -ic \"ros2 topic info -v /$NS/cmd_vel | grep -m1 Type\"' 2>/dev/null || true
echo '== starting the relay: /$NS/cmd_vel_safe -> /$NS/cmd_vel (Ctrl-C to stop) =='
ssh -t $SSH_OPTS $ROBOT 'bash -ic \"$RELAY\"'
echo \"== relay exited (code \$?). Re-run: ssh -t $ROBOT 'bash -ic \\\"$RELAY\\\"' ==\"
exec bash"

gnome-terminal --title="E-STOP ($NS)" -- bash -c "
$ENV
while true; do
  read -r -p '>>> press Enter to E-STOP $NS <<< '
  ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'
  echo 'E-STOP sent. Relaunch the run to clear it.'
done"

gnome-terminal --title="LAPTOP controller ($NS)" -- bash -c "
$ENV
echo '== $NS topics =='
ros2 topic list | grep -E '$NS/(odom|scan|tf)\$' || echo 'no /$NS topics: is the robot on, and is $IP reachable?'
echo '== one /$NS/odom message =='
timeout 15 ros2 topic echo --once /$NS/odom nav_msgs/msg/Odometry | grep -m1 frame_id || echo 'no odometry yet'
echo '== battery =='
timeout 15 ros2 topic echo --once /$NS/battery_state sensor_msgs/msg/BatteryState | grep -m1 '^percentage' || true
echo '== waiting for the relay on the robot =='
until ros2 node list 2>/dev/null | grep -q cmd_vel_relay; do sleep 2; done; echo 'relay is up'
read -r -p 'Keep 1 m clear in front. STEP TEST (0.15 m/s for 3 s): press Enter to run, or type s then Enter to skip: ' ANS
if [ \"\$ANS\" != s ]; then
  mkdir -p results/hardware/$NS
  python3 experiments/hw_step_test.py --v 0.15 --duration 3 --ns $NS --topic /$NS/cmd_vel_safe --out results/hardware/$NS/step_\$(date +%Y%m%d_%H%M%S).csv || true
fi
read -r -p 'delay_compensation to use [0.15]: ' DC; DC=\${DC:-0.15}
read -r -p 'Notes for the run log (optional, e.g. obstacles moved, battery %): ' NOTES
read -r -p 'Place the robot at the start pose. Press Enter to START the figure-8 run ($RUN): '
ros2 launch tb3_mpc real.launch.py namespace:=$NS controller:=nmpc reference:='{\"type\": \"figure8\", \"a\": 0.8}' delay_compensation:=\$DC run_name:=$RUN \${NOTES:+notes:=\"\$NOTES\"}
exec bash"
