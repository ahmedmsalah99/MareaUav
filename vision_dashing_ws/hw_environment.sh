# Sea / real hardware (run on the Pi):  source hw_environment.sh
echo "setting up workspace..."
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS_DIR/install/setup.bash"
#for opencv-3.1 with pkg_config
export PKG_CONFIG_PATH=$PKG_CONFIG_PATH:/usr/local/lib/pkgconfig
# 0 = sim, 1 = mocap, 2 = hw, 3 = mocap in sim (Gazebo flown like the mocap lab)
export M2M_MODE=2
# PX4's DDS namespace (splash) comes from px4/extras.txt on the SD card, not from here.

# CPU priority: lets a launch start flight-critical nodes at a raised priority (nice -5), which a normal user may
# only do with a nice limit. One-time: written with sudo; active from the next login.
NICE_LIMIT_FILE=/etc/security/limits.d/90-marea-nice.conf
if [ ! -f "$NICE_LIMIT_FILE" ]; then
  echo "$USER  -  nice  -10" | sudo tee "$NICE_LIMIT_FILE" >/dev/null && \
    echo "CPU priority limit set ($NICE_LIMIT_FILE): log out and back in (or reboot) for it to apply."
elif [ "$(ulimit -e)" -lt 30 ]; then
  echo "CPU priority limit is set but not active in this shell yet: log out and back in."
fi

echo "done!!!"
