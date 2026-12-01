# Source in every laptop terminal used with the TurtleBot 4 "robot1":  source experiments/tb4_env.sh
# The robot runs a Fast DDS Discovery Server (TurtleBot 4 default setup), so the laptop must join it;
# plain multicast discovery sees nothing (and ~/.bashrc sets ROS_LOCALHOST_ONLY=1).
_TB4_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/ar521_ws/install/setup.bash"
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
export ROS_DISCOVERY_SERVER=";;172.18.43.182:11811;"
# Fast DDS does not load a profiles file from a path containing spaces (this project's path has one)
mkdir -p "$HOME/.ros"
cp "$_TB4_ROOT/ros2_ws/src/tb3_mpc/config/fastdds_super_client_robot1.xml" "$HOME/.ros/fastdds_super_client_robot1.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.ros/fastdds_super_client_robot1.xml"
# restart the CLI daemon with these settings and give it a few seconds to hear from the server
ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1
sleep 4
