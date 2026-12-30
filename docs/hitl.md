# Pi-in-the-loop (mocap sim)

The PC runs Gazebo and PX4 SITL. The Raspberry Pi runs our nodes and the Micro XRCE-DDS
agent, over a wired link (over Wi-Fi: [hitl_wifi.md](hitl_wifi.md)). The Pixracer is not used: leave it disconnected.

| PC (10.0.0.1) | Pi (10.0.0.2) |
|---|---|
| Gazebo: drone, pad, camera, sonar, fake mocap | `ros2_sim_mocap.launch.py` (all our nodes) |
| PX4 SITL, QGroundControl | `MicroXRCEAgent` (PX4 SITL connects to it) |

**What it tests:** our nodes on the Pi's CPU and memory, in closed loop.
**What it does not test:** the serial link to the Pixracer, the real camera driver
(`v4l2_camera`; here the Pi decodes compressed images at Gazebo's rate, so the CPU load
differs), the real sonar, and the real mocap network.

## 1. Network
The Pi 3B+ Ethernet socket on our board is removed: use a **USB-A to Ethernet adapter**
and a cable straight to the PC. Find the interface names with `ip -br link`.

PC:
```bash
sudo nmcli con add type ethernet ifname <pc-iface> con-name pi-link ip4 10.0.0.1/24
sudo nmcli con up pi-link
```
Pi, file `/etc/netplan/60-hitl.yaml`:
```yaml
network:
  version: 2
  ethernets:
    <pi-iface>:
      addresses: [10.0.0.2/24]
      optional: true
```
```bash
sudo chmod 600 /etc/netplan/60-hitl.yaml && sudo netplan apply
ping 10.0.0.1
```
If the PC has a firewall: `sudo ufw allow from 10.0.0.0/24`. Wi-Fi can stay on for SSH,
but turning it off on both avoids ROS traffic going the slow way.

## 2. Same clock on both
The fake mocap poses are stamped with the PC's clock and go into PX4 with that stamp.
```bash
sudo apt install -y chrony          # both (the Pi needs internet for this once)
```
PC, add to `/etc/chrony/chrony.conf`:
```
allow 10.0.0.0/24
local stratum 10
```
Pi, add to `/etc/chrony/chrony.conf`:
```
server 10.0.0.1 iburst prefer
```
`sudo systemctl restart chrony` on both, then on the Pi `chronyc tracking`: the offset
should be a few milliseconds or less. **Remove the Pi's `server` line before flying**, so
only the GPS time sync sets the clock.

## 3. Simulation build for the Pi
The sonar driver is chosen at build time, so this is a **separate** build in
`install_sim`. Either on the PC (Docker):
```bash
cd vision_dashing_ws
M2M_MODE=3 ./pi_docker/build.sh
rsync -a --delete pi_out/install_sim/ pi@10.0.0.2:/home/pi/MareaUav/vision_dashing_ws/install_sim/
```
or on the Pi:
```bash
cd ~/MareaUav/vision_dashing_ws
source /opt/ros/humble/setup.bash
M2M_MODE=3 MAKEFLAGS=-j1 colcon build --parallel-workers 1 --build-base build_sim \
  --install-base install_sim --packages-skip landingplat payload \
  --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers status- console_direct+
```
The PC needs the normal sim build ([simulation.md](simulation.md)) for Gazebo and its plugins.

The Pi also needs `topic_tools` (the sim launch turns Gazebo's sonar scan into a range with
it; it is in [pi_setup.md](pi_setup.md) section 6, the lab launch does not use it):
```bash
sudo apt install -y ros-humble-topic-tools
ros2 pkg prefix topic_tools      # /opt/ros/humble
```

## 4. Point PX4 SITL at the Pi (once)
Start the sim (section 5, step 2), then in the `pxh>` console:
```
param set UXRCE_DDS_AG_IP 167772162
```
(`167772162` is 10.0.0.2.) Restart PX4. Also load `mocap_ekf2_qgc.params` in
QGroundControl, as for mocap sim.

**To go back to normal sim:** `param set UXRCE_DDS_AG_IP 2130706433` (127.0.0.1), restart.

## 5. Run
1. **Pi:** `source ~/MareaUav/vision_dashing_ws/pi_hitl_env.sh && MicroXRCEAgent udp4 -p 8888`
2. **PC:** `source vision_dashing_ws/mocap_sim_env.sh`, then in `PX4-Autopilot`:
   `make px4_sitl gazebo-classic_iris__iris_mocap`
3. **Pi:** `source ~/MareaUav/vision_dashing_ws/pi_hitl_env.sh && ros2 launch load_nodes ros2_sim_mocap.launch.py record:=false`
4. **PC:** `source vision_dashing_ws/mocap_sim_env.sh && python3 vision_dashing_ws/src/px4_bridge/scripts/offboard_arm.py`

Do **not** also launch our nodes on the PC.

## 6. Checks before arming
On the Pi:
```bash
ros2 topic hz /splash/mocap/iris/pose                     # from the PC, steady
ros2 topic hz /splash/apriltag/image/compressed/compressed
ros2 topic hz /splash/fmu/out/vehicle_odometry            # PX4 reaches the agent
htop                                                      # CPU and memory under load
```
To record on the PC instead of the Pi (less load on the Pi):
`ros2 launch load_nodes recording.launch.py` in a PC terminal with `mocap_sim_env.sh`
sourced and the workspace built.
