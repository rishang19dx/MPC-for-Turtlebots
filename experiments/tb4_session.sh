#!/usr/bin/env bash
# TurtleBot 4 hardware session. See docs/hardware_tb4.md.
#   experiments/tb4_session.sh [robot1|robot2]          one Terminator window, split into the three panes
#   experiments/tb4_session.sh [robot1|robot2] <pane>   run one pane in this shell:
#     relay   copy the relay to the robot and run it there (asks for the SSH password once)
#     laptop  checks, step test, then the run; nothing moves until you press Enter
#     estop   press Enter to stop the robot
set -euo pipefail

NS="${1:-robot1}"
PANE="${2:-}"
case "$NS" in
  robot1) IP=172.18.43.182 ;;
  robot2) IP=172.18.43.161 ;;
  *) echo "usage: $0 [robot1|robot2] [relay|laptop|estop]"; exit 1 ;;
esac
SELF="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
cd "$(dirname "$SELF")/.."

laptop_env() { set +u; source experiments/tb4_env.sh "$NS"; set -u; }   # ROS setup files read unset variables

case "$PANE" in
relay)
  ROBOT=ubuntu@$IP
  SSH=(-o ControlMaster=auto -o ControlPath=/tmp/tb4-ssh-%r@%h -o ControlPersist=15m)
  scp "${SSH[@]}" ros2_ws/src/tb3_mpc/tb3_mpc/nodes/cmd_vel_relay.py "$ROBOT:"
  echo "== /$NS/cmd_vel on the robot (expect geometry_msgs/msg/Twist) =="
  ssh "${SSH[@]}" "$ROBOT" "bash -ic 'ros2 topic info -v /$NS/cmd_vel | grep -m1 Type'" 2>/dev/null || true
  echo "== relay /$NS/cmd_vel_safe -> /$NS/cmd_vel (Ctrl-C to stop) =="
  ssh -t "${SSH[@]}" "$ROBOT" "bash -ic 'python3 ~/cmd_vel_relay.py --ros-args -p in_topic:=/$NS/cmd_vel_safe -p out_topic:=/$NS/cmd_vel'"
  ;;
estop)
  laptop_env
  while true; do
    read -r -p ">>> press Enter to E-STOP $NS <<< "
    ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'
    echo 'E-STOP sent. The relay stays stopped until you restart it (Ctrl-C in its pane, then run it again).'
  done
  ;;
laptop)
  laptop_env
  ros2 topic list | grep -E "$NS/(odom|scan|tf)\$" || echo "no /$NS topics: is the robot on and $IP reachable?"
  timeout 15 ros2 topic echo --once "/$NS/battery_state" sensor_msgs/msg/BatteryState | grep -m1 '^percentage' || true
  echo 'waiting for the relay on the robot...'
  until ros2 node list 2>/dev/null | grep -q cmd_vel_relay; do sleep 2; done
  read -r -p 'Relay up. STEP TEST (0.15 m/s for 3 s, keep 1 m clear): Enter to run, s + Enter to skip: ' ANS
  if [ "$ANS" != s ]; then
    mkdir -p "results/hardware/$NS"
    python3 experiments/hw_step_test.py --ns "$NS" --topic "/$NS/cmd_vel_safe" \
      --out "results/hardware/$NS/step_$(date +%Y%m%d_%H%M%S).csv" || true
  fi
  read -r -p 'delay_compensation (use the step test suggestion) [0.15]: ' DC
  read -r -p 'Notes for the run log (optional): ' NOTES
  RUN="${NS}_fig8_nmpc_$(date +%H%M%S)"
  read -r -p "Robot at the start pose? Enter to START $RUN: "
  ros2 launch tb3_mpc real.launch.py "namespace:=$NS" controller:=nmpc 'reference:={"type": "figure8", "a": 0.8}' \
    "delay_compensation:=${DC:-0.15}" "run_name:=$RUN" ${NOTES:+"notes:=$NOTES"}
  ;;
"")
  command -v terminator >/dev/null || { echo "Terminator not installed; run each in its own shell:"
    printf "  $0 $NS %s\n" relay laptop estop; exit 1; }
  CONF="$(mktemp /tmp/tb4-terminator-XXXXXX)"
  pane() { printf '    [[[%s]]]\n      type = Terminal\n      parent = %s\n      order = %s\n      profile = default\n      command = bash "%s" %s %s; exec bash\n' \
             "$1" "$2" "$3" "$SELF" "$NS" "$1"; }
  { printf '[global_config]\n[profiles]\n  [[default]]\n[layouts]\n  [[tb4]]\n'
    printf '    [[[window0]]]\n      type = Window\n      parent = ""\n      size = 1500, 800\n'
    printf '    [[[columns]]]\n      type = HPaned\n      parent = window0\n'
    printf '    [[[rows]]]\n      type = VPaned\n      parent = columns\n      order = 1\n'
    pane relay columns 0; pane laptop rows 0; pane estop rows 1; } > "$CONF"
  # VS Code installed as a snap leaks its GTK paths into its terminal, which breaks GTK apps
  env -u GTK_PATH -u GTK_EXE_PREFIX -u GIO_MODULE_DIR -u GSETTINGS_SCHEMA_DIR -u GTK_IM_MODULE_FILE \
    XDG_DATA_DIRS="${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-${XDG_DATA_DIRS:-}}" terminator -u -g "$CONF" -l tb4 &
  ;;
*) echo "unknown pane '$PANE' (relay | laptop | estop)"; exit 1 ;;
esac
