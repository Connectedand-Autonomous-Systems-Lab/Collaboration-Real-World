# Bash setup generated at 2026-10-23 20:02:20.667059+00:00
# Core ROS setup
source /opt/ros/jazzy/setup.bash
# Additional workspaces
source /home/mayooran/Documents/Jackal_startup/colcon_ws/install/setup.bash
# ROS configuration
export ROS_DOMAIN_ID="4"
export RMW_IMPLEMENTATION="rmw_zenoh_cpp"
export ROS_DISCOVERY_SERVER="192.168.1.8:11811;127.0.0.1:11811;"  # first still points to mini ITX ip because it is the discovery server for all robots, second is localhost for this middleware
if [ -t 0 ]; then
  export ROS_SUPER_CLIENT="True"
else
  unset ROS_SUPER_CLIENT
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET"
unset ROS_STATIC_PEERS
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.1.8:7447"]'
