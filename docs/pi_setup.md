# Raspberry Pi setup (Pi 3B+, Ubuntu 22.04, ROS 2 Humble)

The Pi runs the whole ROS 2 side in the lab: mocap client, bridges, AprilTag, sonar,
guidance, the Micro XRCE-DDS Agent (link to PX4) and the bag recorder.
Follow the steps **in order**. (The development PC is set up in [simulation.md](simulation.md).)

## 1. Ubuntu image
Flash **Ubuntu Server 22.04 LTS (64-bit)** with Raspberry Pi Imager. In the Imager's
settings, before writing: hostname `pi`, user `pi` (+ password), your Wi-Fi, **enable SSH**.

## 2. SSH: local service and Tailscale
On the Pi (first login with keyboard and screen if needed):
```bash
sudo apt update
sudo apt install -y openssh-server avahi-daemon
sudo systemctl enable --now ssh avahi-daemon     # SSH server + mDNS name pi.local
```
**Use Tailscale to connect, even on the same network**: lab/university Wi-Fi and hotspots
often isolate clients from each other, so `ssh pi@pi.local` or the local IP doesn't reach
the Pi. On the Pi once:
```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up            # open the printed link and log in to your tailnet
tailscale status             # the Pi's Tailscale IP (100.x.y.z) and name
```
From the PC (also in the tailnet): `ssh pi@<100.x.y.z or the Tailscale name>`.
On a network without isolation, `ssh pi@pi.local` works too.

## 3. More Wi-Fi networks (netplan)
Edit the netplan file (`ls /etc/netplan/`, e.g. `50-cloud-init.yaml`) and add networks under
`access-points`:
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
Then:
```bash
sudo netplan try       # applies it and rolls back after 120 s unless you press Enter:
                       # a typo can't lock you out of SSH
sudo netplan apply     # once `try` worked: make it permanent
```

## 4. Swap
The Pi 3 has 1 GB RAM: the build freezes the Pi without swap.
```bash
# ⚠ TO FILL IN: the swap commands we used on the Pi
```

## 5. ROS 2 Humble
```bash
sudo apt install -y software-properties-common curl locales
sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-ros-base ros-dev-tools
```

## 6. ROS 2 packages used by our launches
```bash
sudo apt install -y ros-humble-v4l2-camera ros-humble-image-transport-plugins \
                    ros-humble-topic-tools ros-humble-rosbag2-storage-default-plugins
```

## 7. Libraries our packages need
* **AprilTag library** (AprilRobotics), built from source with the **same version as the
  PC** (`apriltag2_node` sets `debug` as an `int`; a different version fails with
  `'debug' expected bool`):
  ```bash
  # ⚠ TO FILL IN: clone / version / cmake commands we used for the apriltag library
  ```
  Its install puts the headers in `include/apriltag/`; our `apriltag2_node` CMake already
  adds that folder (else `apriltag.h: No such file or directory`).
* **wiringPi** (HC-SR04 driver, GPIO): check with `gpio -v` (we have 3.20).
* **Micro XRCE-DDS Agent:**
  ```bash
  cd ~ && git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
  cd Micro-XRCE-DDS-Agent && mkdir build && cd build
  cmake .. && make && sudo make install
  sudo ldconfig                  # else its libraries aren't found
  ```

## 8. Get the code (shallow, with the px4_msgs submodule)
The full history is too heavy for the Pi: take only the latest commit of the Pi branch, with
the `px4_msgs` submodule. The repository is private: use your GitHub credentials (token).
```bash
cd ~
git clone --depth 1 --recurse-submodules --shallow-submodules \
    -b humble_full_merge_heave_est_pi https://github.com/ahmedmsalah99/MareaUav.git
```
**Update later** (no merging on the Pi; local changes are thrown away):
```bash
cd ~/MareaUav
git fetch --depth 1 origin humble_full_merge_heave_est_pi
git reset --hard FETCH_HEAD
git submodule update --init --depth 1
git log -1 --oneline           # check it is the commit you expect
```
New code reaches the Pi branch by merging `humble_full_merge_heave_est` into
`humble_full_merge_heave_est_pi` on the PC and pushing.

## 9. Serial port to the Pixracer
The Pixracer's TELEM2 is wired to the Pi's GPIO UART, `/dev/ttyAMA0` (launch argument
`agent_device`).
* **Wiring:** Pixracer TX -> Pi RX (GPIO15, pin 10), Pixracer RX -> Pi TX (GPIO14, pin 8),
  GND to GND.
* **Give the UART to the GPIO pins (Bluetooth off):** add to **`/boot/firmware/config.txt`**:
  ```
  enable_uart=1
  dtoverlay=disable-bt
  ```
  then `sudo systemctl disable hciuart`.
* **No login console on it:** in **`/boot/firmware/cmdline.txt`** remove
  `console=serial0,115200` (or `console=ttyAMA0,...`), then
  `sudo systemctl disable --now serial-getty@ttyAMA0.service`.
* **Permission:** `sudo usermod -aG dialout pi`.
* **Reboot and check:** `ls -l /dev/serial0` must point to `ttyAMA0`;
  `systemctl is-active serial-getty@ttyAMA0` must say `inactive`.

## 10. Camera
The Pi camera v2 runs on the legacy camera stack and is read by `v4l2_camera` (`/dev/video0`).
```bash
# ⚠ TO FILL IN: what we set to enable the legacy camera
ls /dev/video0                 # check
```

## 11. Build
```bash
cd ~/MareaUav/vision_dashing_ws
export M2M_MODE=1                      # build-time: real sonar driver (1 = mocap lab, 2 = sea)
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j1 colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --event-handlers status- console_direct+
```
* `MAKEFLAGS=-j1`, `--parallel-workers 1`: one compile at a time, so the Pi doesn't freeze.
* `--event-handlers status-`: avoids colcon's status-line crash
  (`can't multiply sequence by NoneType`).
* One package only: add `--packages-select <pkg>` right after `colcon build` (before
  `--cmake-args`).
* After editing a yaml, launch or mission file, rebuild the package that installs it (the
  landing yaml files and missions: `guidance_system`).

## 12. GPS clock: `time_synchro_gps_sys` (after every build of it)
The Pi has no battery clock; `time_synchro_gps_sys` sets it from PX4's GPS time, then exits.
It needs a capability instead of sudo, and the ROS libraries registered with the system
loader (a program with a capability ignores `LD_LIBRARY_PATH`). One script does both:
```bash
cd ~/MareaUav/vision_dashing_ws
./pi_time_sync_setup.sh                # sudo password; ld.so.conf entry, ldconfig, setcap, check
```
Run it again after every rebuild of `time_synchro_gps_sys` or `px4_msgs`.
On lab days use GPS as the only time source: `sudo timedatectl set-ntp false`.

## 13. Every terminal
```bash
cd ~/MareaUav/vision_dashing_ws
source mocap_environment.sh            # ROS 2 + workspace + M2M_MODE=1
```
Then follow [mocap_lab.md](mocap_lab.md).
