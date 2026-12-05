# Mocap lab, real drone (run on the Pi):  source mocap_environment.sh
echo "setting up workspace..."
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS_DIR/install/setup.bash"
#for opencv-3.1 with pkg_config
export PKG_CONFIG_PATH=$PKG_CONFIG_PATH:/usr/local/lib/pkgconfig
# 0 = sim, 1 = mocap, 2 = hw, 3 = mocap in sim (Gazebo flown like the mocap lab)
export M2M_MODE=1
# PX4's DDS namespace (splash) comes from px4/extras.txt on the SD card, not from here.

echo "done!!!"
