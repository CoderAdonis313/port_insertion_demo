source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")"
rviz2 -d ../bots_display.rviz --ros-args -p use_sim_time:=true