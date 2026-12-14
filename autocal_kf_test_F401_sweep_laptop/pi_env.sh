# source this in every terminal ON THE RASPBERRY PI (Jazzy)
source /opt/ros/jazzy/setup.bash
source ~/sweep_pi_ws/install/setup.bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
