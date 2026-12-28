# Source on the Raspberry Pi for Pi-in-the-loop (docs/hitl.md). Uses the simulation build
# in install_sim; the flight build in install/ is left alone.
source /opt/ros/humble/setup.bash
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$WS_DIR/install_sim/setup.bash"
export M2M_MODE=3                 # mocap in sim
export PX4_UXRCE_DDS_NS=splash    # same namespace as PX4 SITL on the PC
