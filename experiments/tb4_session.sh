#!/usr/bin/env bash
# Open the three terminals of a TurtleBot 4 (robot1) hardware session. See docs/hardware_tb4.md.
#   1. ROBOT  : copy the relay to the robot, check /robot1/cmd_vel, start the relay (asks for the SSH password once)
#   2. LAPTOP : environment + topic checks, then the step test and the run, each only after you press Enter
#   3. E-STOP : press Enter to stop the run
# Usage (project root):  experiments/tb4_session.sh [run_name]
set -euo pipefail

ROBOT=ubuntu@172.18.43.182
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUN="${1:-tb4_fig8_nmpc_$(date +%H%M%S)}"
SSH_OPTS="-o ControlMaster=auto -o ControlPath=/tmp/tb4-ssh-%r@%h -o ControlPersist=15m"
ENV="source /opt/ros/humble/setup.bash; source \$HOME/ar521_ws/install/setup.bash; export ROS_DOMAIN_ID=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; cd '$ROOT'"

gnome-terminal --title="ROBOT relay (172.18.43.182)" -- bash -c "
echo '== copying the relay to the robot (SSH password once) =='
scp $SSH_OPTS '$ROOT/ros2_ws/src/tb3_mpc/tb3_mpc/nodes/cmd_vel_relay.py' $ROBOT:~/ || { echo 'copy failed'; exec bash; }
echo '== /robot1/cmd_vel on the robot (expect geometry_msgs/msg/Twist) =='
ssh $SSH_OPTS $ROBOT 'bash -ic \"ros2 topic info -v /robot1/cmd_vel | grep -m1 Type\"'
echo '== starting the relay: /cmd_vel_safe -> /robot1/cmd_vel (Ctrl-C to stop) =='
ssh -t $SSH_OPTS $ROBOT 'bash -ic \"python3 ~/cmd_vel_relay.py --ros-args -p out_topic:=/robot1/cmd_vel\"'
exec bash"

gnome-terminal --title="E-STOP" -- bash -c "
$ENV
while true; do
  read -r -p '>>> press Enter to E-STOP the robot <<< '
  ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'
  echo 'E-STOP sent. Relaunch the run to clear it.'
done"

gnome-terminal --title="LAPTOP controller" -- bash -c "
$ENV
echo '== robot topics on ROS_DOMAIN_ID=1 =='
ros2 topic list | grep robot1 || echo 'no /robot1 topics: check Wi-Fi and the domain id'
echo '== /robot1/odom rate (about 20 Hz expected) =='
timeout 5 ros2 topic hz /robot1/odom | tail -2
echo '== waiting for the relay on the robot =='
until ros2 node list 2>/dev/null | grep -q cmd_vel_relay; do sleep 1; done; echo 'relay is up'
read -r -p 'Keep 1 m clear in front. Press Enter for the STEP TEST (0.15 m/s for 3 s), or Ctrl-C to skip: '
python3 experiments/hw_step_test.py --v 0.15 --duration 3 --out results/step_test_tb4.csv || true
read -r -p 'delay_compensation to use [0.15]: ' DC; DC=\${DC:-0.15}
read -r -p 'Place the robot at the start pose. Press Enter to START the figure-8 run ($RUN): '
ros2 launch tb3_mpc real.launch.py controller:=nmpc reference:='{\"type\": \"figure8\", \"a\": 0.8}' delay_compensation:=\$DC run_name:=$RUN
exec bash"
