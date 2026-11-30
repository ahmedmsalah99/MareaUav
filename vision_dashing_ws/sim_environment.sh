echo "setting up workspace..."
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS_DIR/install/setup.bash"
#for opencv-3.1 with pkg_config
export PKG_CONFIG_PATH=$PKG_CONFIG_PATH:/usr/local/lib/pkgconfig
# 0 = sim, 1 = mocap, 2 = hw, 3 = mocap in sim (Gazebo flown like the mocap lab)
export M2M_MODE=0
# PX4 SITL puts its DDS topics under /splash (read by PX4's startup script). Source this
# file in the PX4/Gazebo terminal too. The real drone uses px4/extras.txt on the SD card.
export PX4_UXRCE_DDS_NS=splash
export TURTLEBOT3_MODEL=waffle

echo "done!!!"
