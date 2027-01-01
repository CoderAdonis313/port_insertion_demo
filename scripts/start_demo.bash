echo "INFO: Sourcing the workspace here"
source /opt/ros/jazzy/setup.bash
cd $HOME/Dev/ros2_codes/port_ws
source install/setup.bash

echo "INFO: Waiting for mpose to boot"
sleep 10

echo "INFO: Starting the demo"
