# Source in every laptop terminal used with a TurtleBot 4:
#   source experiments/tb4_env.sh            # robot1 (default)
#   source experiments/tb4_env.sh robot2
# Each TurtleBot 4 runs its own Fast DDS Discovery Server (TurtleBot 4 default setup), so the laptop
# must join that robot's server; plain multicast discovery sees nothing on the campus Wi-Fi
# (and ~/.bashrc sets ROS_LOCALHOST_ONLY=1).
#
#   robot    address          domain  discovery server id
#   robot1   172.18.43.182    1       2
#   robot2   172.18.43.161    1       3
TB4_ROBOT="${1:-${TB4_ROBOT:-robot1}}"
case "$TB4_ROBOT" in
  robot1) TB4_IP=172.18.43.182; _TB4_SID=2 ;;
  robot2) TB4_IP=172.18.43.161; _TB4_SID=3 ;;
  *) echo "tb4_env.sh: unknown robot '$TB4_ROBOT' (robot1 | robot2)"; return 1 2>/dev/null || exit 1 ;;
esac
export TB4_ROBOT TB4_IP
source /opt/ros/humble/setup.bash
source "$HOME/ar521_ws/install/setup.bash"
export ROS_DOMAIN_ID=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
# ROS_DISCOVERY_SERVER lists servers by id: the address sits after <id> semicolons
export ROS_DISCOVERY_SERVER="$(printf ';%.0s' $(seq 1 $_TB4_SID))$TB4_IP:11811;"
# Super-client profile so the ros2 CLI sees every topic. Written to ~/.ros because Fast DDS does not
# load a profiles file from a path containing spaces (this project's path has one).
mkdir -p "$HOME/.ros"
FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.ros/fastdds_super_client_$TB4_ROBOT.xml"
cat > "$FASTRTPS_DEFAULT_PROFILES_FILE" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <participant profile_name="super_client_profile" is_default_profile="true">
      <rtps><builtin><discovery_config>
        <discoveryProtocol>SUPER_CLIENT</discoveryProtocol>
        <discoveryServersList>
          <RemoteServer prefix="44.53.$(printf '%02x' $_TB4_SID).5f.45.50.52.4f.53.49.4d.41">
            <metatrafficUnicastLocatorList>
              <locator><udpv4><address>$TB4_IP</address><port>11811</port></udpv4></locator>
            </metatrafficUnicastLocatorList>
          </RemoteServer>
        </discoveryServersList>
      </discovery_config></builtin></rtps>
    </participant>
  </profiles>
</dds>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE
# restart the CLI daemon with these settings and give it a few seconds to hear from the server
ros2 daemon stop >/dev/null 2>&1
ros2 daemon start >/dev/null 2>&1
sleep 5
echo "tb4_env: $TB4_ROBOT at $TB4_IP (domain $ROS_DOMAIN_ID, discovery server id $_TB4_SID)"
