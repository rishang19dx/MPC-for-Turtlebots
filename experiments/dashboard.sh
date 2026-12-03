#!/usr/bin/env bash
# Robot dashboard in the browser: live map, health, plots, start/stop, E-STOP.
#   experiments/dashboard.sh [robot1|robot2|sim] [port]
# The command relay still runs on the robot in its own terminal (experiments/tb4_session.sh opens it).
set -eo pipefail
ROBOT="${1:-robot1}"
PORT="${2:-8765}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
if [ "$ROBOT" = sim ]; then
  source /opt/ros/humble/setup.bash
  source "$HOME/ar521_ws/install/setup.bash"
else
  source experiments/tb4_env.sh "$ROBOT"
fi
# VS Code installed as a snap leaks GTK/GSettings paths into its terminal; RViz, Gazebo and the browser
# crash or refuse to open with them, so clear them for everything started from here
unset GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR GTK_IM_MODULE_FILE
[ -n "$XDG_DATA_DIRS_VSCODE_SNAP_ORIG" ] && export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
# open the page once the server answers
( for _ in $(seq 40); do curl -s -o /dev/null "http://localhost:$PORT/api/info" && break; sleep 0.25; done
  xdg-open "http://localhost:$PORT" >/dev/null 2>&1 ) &
exec python3 experiments/dashboard/server.py "$ROBOT" --port "$PORT"
