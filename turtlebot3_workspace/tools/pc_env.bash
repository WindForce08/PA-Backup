# PC terminal for talking to the bringup running on the Pi.
#   source ~/GIT/turtlebot3_workspace/tools/pc_env.bash      (PI_IP=<addr> to skip the search)
#   ros2 run teleop keyboard_teleop
_here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$_here/pi.conf"
if [ -z "${PI_IP:-}" ]; then
  PI_IP=$(bash "$_here/pi.sh" find 2>/dev/null | awk '/^Pi:/{print $2}')
fi
if [ -z "${PI_IP:-}" ]; then
  echo "pc_env: Pi not found (PI_IP=<addr> source tools/pc_env.bash)" >&2
  return 1
fi
source /opt/ros/lyrical/setup.bash
source "$(dirname "$_here")/install/setup.bash"
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=$TB3_DOMAIN
export ROS_STATIC_PEERS=$PI_IP
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_DEFAULT_PROFILES_FILE=$_here/fastdds_peers.xml
export PI_IP
echo "pc_env: domain $ROS_DOMAIN_ID, Pi $PI_IP"
unset _here
