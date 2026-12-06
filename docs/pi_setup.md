# Raspberry Pi setup (Pi 3, Ubuntu 22.04, ROS 2 Humble)

The Pi runs the whole ROS 2 side in the lab: mocap client, bridges, AprilTag, sonar,
guidance, the Micro XRCE-DDS Agent (link to PX4) and the bag recorder.
User `pi`, workspace `~/MareaUav/vision_dashing_ws`.

## 1. Network

### Connect to the Pi
* Same Wi-Fi as your PC: `ssh pi@pi.local` (avahi/mDNS). If `pi.local` doesn't resolve,
  use the IP (`hostname -I` on the Pi, or the router's client list).
* Anywhere (other network, no mDNS): **Tailscale**. `sudo tailscale up` once on the Pi, then
  `ssh pi@<tailscale name or 100.x IP>` from a PC in the same tailnet.

### Add a Wi-Fi network (netplan)
Edit the netplan file (`ls /etc/netplan/`, usually `50-cloud-init.yaml`), add the network
under `wifis: wlan0: access-points:`:
```yaml
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: true
      optional: true
      access-points:
        "LabWifi":
          password: "..."
        "HomeWifi":
          password: "..."
```
Then `sudo netplan try` (it rolls back by itself after 120 s if you lose the connection),
and `sudo netplan apply` once it works. **Never `apply` a netplan you haven't `try`'d over
SSH**: a typo cuts you off and you need a keyboard and screen on the Pi.

The Pi and the Motive PC must be on the **same network** (NatNet multicast), see
[mocap_lab.md](mocap_lab.md).

## 2. ROS 2 and tools
ROS 2 Humble (`ros-humble-ros-base` is enough on the Pi) plus the packages the launch uses:
```bash
sudo apt install ros-humble-v4l2-camera ros-humble-image-transport-plugins \
                 ros-humble-topic-tools ros-humble-rosbag2-storage-default-plugins
```
The HC-SR04 driver needs **wiringPi** (`find_library(wiringPi)` in `ultrasonic_sensor`).

### Micro XRCE-DDS Agent
```bash
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. && make && sudo make install && sudo ldconfig
```
The launch starts it (`MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 2000000`).

### Serial port to the Pixracer
The Pixracer's TELEM2 is wired to the Pi's GPIO UART, `/dev/ttyAMA0` (launch argument
`agent_device`). That UART must be free: no serial login console on it and Bluetooth not
using it (on Pi 3: `dtoverlay=disable-bt` in `/boot/firmware/config.txt`, and
`console=serial0,...` removed from `/boot/firmware/cmdline.txt`). Your user must be in the
`dialout` group (`sudo usermod -aG dialout pi`, then log in again).

## 3. Build the workspace on the Pi
```bash
cd ~/MareaUav/vision_dashing_ws
export M2M_MODE=1                      # build-time: real sonar driver (wiringPi), not the sim one
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip landingplat payload    # Gazebo plugins: not on the Pi
source install/setup.bash
```
* `M2M_MODE` must be **1 (or 2) when building on the Pi**: `ultrasonic_sensor` picks the real
  or the sim driver at build time.
* `--symlink-install`: yaml/launch/mission edits in `src/` apply at the next launch without
  rebuilding. Without it, rebuild the package that installs the file (the landing yaml
  files are installed by **`guidance_system`**, not `common`).
* Rebuild only what changed, e.g. `colcon build --packages-select guidance_system`
  (full builds take long on a Pi 3).
* Never edit files in `install/`: they are copies (or links) and get overwritten.

### Every terminal
```bash
cd ~/MareaUav/vision_dashing_ws
source mocap_environment.sh            # ROS 2 + workspace + M2M_MODE=1
```

## 4. GPS clock: `time_synchro_gps_sys`
The Pi has no battery clock. `time_synchro_gps_sys` sets it from PX4's GPS time (and PX4's
global origin), then exits. Setting the clock needs a capability instead of sudo, and a
program with a capability ignores `LD_LIBRARY_PATH`, so the ROS libraries must be known to
the system loader. One script does both:
```bash
cd ~/MareaUav/vision_dashing_ws
./pi_time_sync_setup.sh                # sudo password; writes /etc/ld.so.conf.d/ros2_marea.conf,
                                       # ldconfig, setcap cap_sys_time, checks the libraries
```
**Re-run it after every rebuild of `time_synchro_gps_sys` or `px4_msgs`** (a new binary loses
the capability). Symptom if you forget: `error while loading shared libraries: librclcpp.so`
or `clock_settime failed: Operation not permitted`.

Clock rules (see [troubleshooting.md](troubleshooting.md#mocap-samples-stale-by-30-s-790-s)):
* The mocap launch starts `mocap_optitrack` only **after** the GPS sync has finished
  (+2 s, `mocap_after_gps_sync_s`), because the mocap node never re-learns its clock offset
  after a jump. It therefore needs a GPS fix with UTC time.
* Use one time source: on lab days turn NTP off (`sudo timedatectl set-ntp false`) so NTP and
  GPS don't both jump the clock.

## 5. Keep the Pi light
A Pi 3 is near its limit with the full launch. What helped:
* **No automatic updates** (they took a whole core in the middle of a flight session):
  ```bash
  sudo systemctl disable --now unattended-upgrades apt-daily.timer apt-daily-upgrade.timer
  sudo snap refresh --hold
  ```
  Update by hand when not flying.
* `apriltag2_rescue_node` and `payload_releaser` are not started by the launch files
  (commented out; ~60 % of a core).
* No leftover processes from a previous run: after Ctrl+C, check
  `pgrep -a MicroXRCEAgent` and `ps aux | grep -E "ros2|vision_dashing_ws"`; `pkill` what is
  left, or reboot the Pi. Two agents on one serial port break the link.
* Check with `top` (press `1` for each core): during a run it should not sit at 0 % idle.

`ros2 topic echo` is slow on the Pi and lags on fast topics: use
`--field <name> --qos-depth 1 --qos-reliability best_effort` or `ros2 topic hz`.
