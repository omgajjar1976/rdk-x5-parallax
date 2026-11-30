# source this (bash or zsh) to run the stack without the board: ROS 2 Jazzy, the board's message types, local-only DDS
# Once:  (cd sim/standin/ros_ws && colcon build)
# PYDEV_DEMO: debian/app/pydev_demo of https://github.com/D-Robotics/x5-hobot-sp-samples (or a copy of /app/pydev_demo)
if [ -n "$ZSH_VERSION" ]; then STANDIN_DIR=${${(%):-%x}:A:h}; source /opt/ros/jazzy/setup.zsh; source "$STANDIN_DIR/ros_ws/install/setup.zsh"
else STANDIN_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); source /opt/ros/jazzy/setup.bash; source "$STANDIN_DIR/ros_ws/install/setup.bash"; fi
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$STANDIN_DIR/cyclonedds_local.xml
export PYDEV_DEMO=${PYDEV_DEMO:-$STANDIN_DIR/pydev_demo}
