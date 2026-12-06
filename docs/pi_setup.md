# Raspberry Pi setup (Pi 3, Ubuntu 22.04, ROS 2 Humble)

The Pi runs the whole ROS 2 side in the lab: mocap client, bridges, AprilTag, sonar,
guidance, the Micro XRCE-DDS Agent (link to PX4) and the bag recorder.
Follow the steps **in order**: each one prepares the next. Steps marked **(PC too)** are
the same on the development PC (Ubuntu 22.04).

## 1. Ubuntu image
Flash **Ubuntu Server 22.04 LTS (64-bit)** with Raspberry Pi Imager. In the Imager's
settings, before writing:
* hostname `pi`, user `pi` (+ password);
* your Wi-Fi network;
* **enable SSH** (password login).

So the Pi joins the network and accepts SSH on the first boot, no screen needed.

## 2. SSH and finding the Pi
On the Pi (first login with keyboard/screen if the Imager settings didn't apply):
```bash
sudo apt update
sudo apt install -y openssh-server avahi-daemon
sudo systemctl enable --now ssh avahi-daemon     # ssh server + mDNS (makes pi.local work)
```
From the PC, on the same network:
```bash
ssh pi@pi.local          # or ssh pi@<ip>  (hostname -I on the Pi)
```
From another network: **Tailscale**, on the Pi once:
```bash
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up        # open the printed link to add the Pi to your tailnet
```
then `ssh pi@<tailscale name or 100.x IP>` from a PC in the same tailnet.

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
Apply **with `try` first** (it rolls back after 120 s unless you confirm, so a mistake
can't lock you out over SSH):
```bash
sudo netplan try         # press Enter to keep it once you still have the connection
```
The Pi and the Motive PC must be on the **same network** in the lab.

## 4. Swap (Pi only)
The Pi 3 has 1 GB RAM; building the workspace runs out of memory without swap:
```bash
sudo fallocate -l 4G /swapfile && sudo chmod 600 /swapfile
sudo mkswap /swapfile && sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```

## 5. ROS 2 Humble (PC too)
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
sudo apt install -y ros-humble-ros-base ros-dev-tools        # Pi
# PC: sudo apt install -y ros-humble-desktop ros-dev-tools
```

## 6. ROS 2 packages used by our launches (PC too)
```bash
sudo apt install -y ros-humble-v4l2-camera ros-humble-image-transport-plugins \
                    ros-humble-topic-tools ros-humble-rosbag2-storage-default-plugins
# PC only (simulation): sudo apt install -y ros-humble-gazebo-ros-pkgs
```

## 7. Get the code
```bash
cd ~
git clone https://github.com/ahmedmsalah99/MareaUav.git
cd MareaUav && git checkout humble_full_merge_heave_est      # the Pi branch: humble_full_merge_heave_est_pi
```

## 8. Dependencies of our packages (PC too)
**rosdep** installs everything our `package.xml` files declare (Eigen, OpenCV, apriltag,
yaml-cpp, ...):
```bash
sudo rosdep init          # once per machine (skip if it says it is already initialised)
rosdep update
cd ~/MareaUav/vision_dashing_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```
Not covered by rosdep:
* **wiringPi** (Pi only, HC-SR04 driver): build its `.deb` from
  `https://github.com/WiringPi/WiringPi` (its README: `./build debian`, then
  `sudo apt install ./<the .deb it made>`).
* **Micro XRCE-DDS Agent** (Pi, and PC for simulation):
  ```bash
  cd ~ && git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
  cd Micro-XRCE-DDS-Agent && mkdir build && cd build
  cmake .. && make && sudo make install && sudo ldconfig      # ldconfig: else its libraries aren't found
  ```

## 9. Serial port to the Pixracer (Pi only)
The Pixracer's TELEM2 is wired to the Pi's GPIO UART, `/dev/ttyAMA0` (launch argument
`agent_device`).
* **Free the UART from Bluetooth** (Pi 3): add `dtoverlay=disable-bt` to
  `/boot/firmware/config.txt`.
* **No login console on it:** remove `console=serial0,115200` from
  `/boot/firmware/cmdline.txt`.
* **Permission for your user:** `sudo usermod -aG dialout pi`.
* Reboot, then check `ls -l /dev/ttyAMA0` (group `dialout`).

## 10. Build
**Pi:**
```bash
cd ~/MareaUav/vision_dashing_ws
export M2M_MODE=1                      # build-time: real sonar driver (wiringPi)
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j1 colcon build --executor sequential --packages-skip landingplat payload
```
* `M2M_MODE=1`: `ultrasonic_sensor` picks the real driver at build time.
* `-j1` / `sequential`: one compile at a time, so the Pi doesn't run out of memory.
* `landingplat`, `payload`: Gazebo plugins, not on the Pi.

**PC (simulation):** `export M2M_MODE=0` (or 3), then `colcon build`
(see [simulation.md](simulation.md)).

After editing a yaml, launch or mission file in `src/`, rebuild the package that installs it
(`colcon build --packages-select <pkg>`): the nodes read the installed copy. The landing
yaml files and missions are installed by **`guidance_system`**.

## 11. GPS clock: `time_synchro_gps_sys` (Pi, after every build of it)
The Pi has no battery clock; `time_synchro_gps_sys` sets it from PX4's GPS time, then exits.
It needs a capability instead of sudo, and the ROS libraries registered with the system
loader (a program with a capability ignores `LD_LIBRARY_PATH`). One script does both:
```bash
cd ~/MareaUav/vision_dashing_ws
./pi_time_sync_setup.sh                # sudo password; ld.so.conf entry, ldconfig, setcap, check
```
Run it again after every rebuild of `time_synchro_gps_sys` or `px4_msgs` (a new binary loses
the capability).

On lab days use GPS as the only time source: `sudo timedatectl set-ntp false`.

## 12. Every terminal
```bash
cd ~/MareaUav/vision_dashing_ws
source mocap_environment.sh            # ROS 2 + workspace + M2M_MODE=1
```
Then follow [mocap_lab.md](mocap_lab.md).
