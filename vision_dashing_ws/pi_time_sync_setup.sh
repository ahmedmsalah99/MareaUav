#!/bin/bash
# Lets time_synchro_gps_sys set the Pi clock from GPS without sudo (see README,
# "Mocap lab on the Pi"). Run once after every build of time_synchro_gps_sys or
# px4_msgs:   ./pi_time_sync_setup.sh     (asks for the sudo password)
#
# 1. setcap cap_sys_time: the node may call clock_settime as a normal user.
# 2. A program with a capability ignores LD_LIBRARY_PATH, so the ROS libraries it
#    needs are registered with the system loader in /etc/ld.so.conf.d/ros2_marea.conf.
set -e
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$WS_DIR/install/time_synchro_gps_sys/lib/time_synchro_gps_sys/time_synchro_gps_sys_main"
CONF=/etc/ld.so.conf.d/ros2_marea.conf

[ -x "$BIN" ] || { echo "not built: $BIN (colcon build --packages-select time_synchro_gps_sys)"; exit 1; }

echo "writing $CONF"
sudo tee "$CONF" > /dev/null <<CONF_EOF
/opt/ros/humble/lib
/opt/ros/humble/lib/$(uname -m)-linux-gnu
$WS_DIR/install/px4_msgs/lib
CONF_EOF
sudo ldconfig

echo "setcap cap_sys_time on $BIN"
sudo setcap cap_sys_time+ep "$BIN"
getcap "$BIN"

# Check: libraries resolvable without LD_LIBRARY_PATH (as the program will see them).
MISSING=$(env -u LD_LIBRARY_PATH ldd "$BIN" | grep "not found" || true)
if [ -n "$MISSING" ]; then
  echo "still missing (add their folders to $CONF, then sudo ldconfig):"
  echo "$MISSING"
  exit 1
fi
echo "done: time_synchro_gps_sys can set the clock"
