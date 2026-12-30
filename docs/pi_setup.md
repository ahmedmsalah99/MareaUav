# Raspberry Pi setup (Pi 3B+, Ubuntu 22.04, ROS 2 Humble)

The Pi runs the whole ROS 2 side in the lab: mocap client, bridges, AprilTag, sonar,
guidance, the Micro XRCE-DDS Agent (link to PX4) and the bag recorder.
Follow the steps **in order**. (The development PC is set up in [simulation.md](simulation.md).)

Testing the Pi with a simulated drone: [hitl.md](hitl.md).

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
The Pi 3 has 1 GB RAM: the build freezes the Pi without swap. A 2 GB swap file, permanent
across reboots:
```bash
sudo fallocate -l 2G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
echo '/swapfile none swap sw 0 0' | sudo tee -a /etc/fstab
```
Check: `swapon --show` and `grep swap /etc/fstab`.

## 4b. SD-card writeback (recording)
Recording a bag writes to the SD card in big bursts that stall the Pi (the mission flickers
"not ready"). Smaller, more frequent flushes avoid it. `mocap_environment.sh` and
`hw_environment.sh` set this once (sudo); by hand:
```bash
printf 'vm.dirty_background_bytes = 1048576\nvm.dirty_bytes = 4194304\n' | sudo tee /etc/sysctl.d/90-marea-writeback.conf
sudo sysctl --system
```
Check: `sysctl vm.dirty_background_bytes vm.dirty_bytes` → 1048576 and 4194304.

## 5. ROS 2 Humble
Locale (ROS 2 needs UTF-8):
```bash
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
```
ROS 2 apt source (the `ros2-apt-source` package), then Humble:
```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-humble-ros-base ros-dev-tools
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

## 6. ROS 2 packages used by our launches
```bash
sudo apt install -y ros-humble-v4l2-camera ros-humble-image-transport-plugins \
                    ros-humble-topic-tools ros-humble-rosbag2-storage-default-plugins \
                    ros-humble-rosbag2-storage-mcap    # the recorder's default format
```
**AprilTag library: 3.0.x from source, not `ros-humble-apriltag`.** Our nodes set the
detector's `debug` as an `int`; from 3.3.0 it is a `bool`, and the node dies with
`parameter 'debug' has invalid type: expected [bool] got [integer]`. The apt package is
3.4.x.
```bash
cd ~
git clone --depth 1 -b v3.0.0 https://github.com/AprilRobotics/apriltag.git
cd apriltag
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j1
sudo cmake --install build && sudo ldconfig
```
If `ros-humble-apriltag` is already installed, ROS finds it first: remove it
(`sudo apt remove ros-humble-apriltag`) and rebuild `apriltag2_node` and
`apriltag2_rescue_node` from a clean `build/` folder. The headers install in an `apriltag/`
subfolder, which our CMake adds to the include path.

The Docker build (`vision_dashing_ws/pi_docker/Dockerfile`) does this itself, with the
library linked **statically** into our nodes (it changes `SHARED` to `STATIC` in AprilTag's
`CMakeLists.txt`), so a Docker-built `install/` does not use the Pi's library.

## 7. Libraries our packages need
**wiringPi** (HC-SR04 driver, GPIO): build the `.deb` from the maintained fork:
```bash
sudo apt install -y git build-essential
cd ~
git clone https://github.com/WiringPi/WiringPi.git
cd WiringPi
./build debian
mv debian-template/wiringpi_*.deb .
sudo apt install -y ./wiringpi_*.deb
```
Check: `gpio -v` (3.x) and `dpkg -l | grep wiringpi`.

**Micro XRCE-DDS Agent v2.4.2** (the version PX4 lists for Humble), standalone:
```bash
cd ~
git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
sed -i 's/2\.12\.x/v2.12.1/' CMakeLists.txt     # else: "failed to checkout tag 2.12.x"
mkdir build && cd build
cmake .. && make -j1 && sudo make install && sudo ldconfig /usr/local/lib/
```
(The launch starts it; no need to run it by hand.)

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
* **Give the UART to the GPIO pins (Bluetooth off):** in **`/boot/firmware/config.txt`**,
  under `[all]`, add:
  ```
  enable_uart=1
  dtoverlay=disable-bt
  ```
* **No login console on it:** in **`/boot/firmware/cmdline.txt`** remove
  `console=serial0,115200`.
* **Permission:** `sudo usermod -aG dialout $USER`.
* **Reboot and check:** `ls -l /dev/serial0` must point to `ttyAMA0`.

## 10. Camera (Pi camera v2, legacy stack)
In **`/boot/firmware/config.txt`**, under `[all]`:
```
camera_auto_detect=0      # was 1
start_x=1
gpu_mem=128
```
Tools: `sudo apt install -y libraspberrypi-bin v4l-utils`. Reboot, then check:
```bash
vcgencmd get_camera        # supported=1 detected=1
ls /dev/video0
```
If it is still not supported, change `dtoverlay=vc4-kms-v3d` to `dtoverlay=vc4-fkms-v3d` in
the same file and reboot.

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

### Building on a PC instead (Docker)
The Pi is `arm64`; `vision_dashing_ws/pi_docker/` builds the workspace for it on a PC with
Docker, in an emulated Ubuntu 22.04 / ROS 2 Humble container.

**Before the first build: a current arm64 emulator (QEMU).** With an old one, building the
image fails with `qemu: uncaught target signal 11 (Segmentation fault)` (in `libc-bin`).
`build.sh` installs QEMU only when none is registered, so it won't replace an old one:
```bash
docker pull tonistiigi/binfmt:latest
docker run --privileged --rm tonistiigi/binfmt --uninstall qemu-aarch64   # an error here is fine if none was registered
docker run --privileged --rm tonistiigi/binfmt --install arm64
docker run --rm --platform linux/arm64 ubuntu:22.04 uname -m               # must print aarch64
```
This changes a **system-wide** setting: the emulator is registered in the Linux kernel, which
the whole PC and all containers share. It only affects running arm64 programs and is gone at
the next reboot; to remove it sooner, run the `--uninstall` line again. If a distribution
package (`qemu-user-static`) registers an old QEMU at boot, repeat these steps after rebooting.

Then build:
```bash
cd <repo>/vision_dashing_ws
git submodule update --init --depth 1               # px4_msgs
./pi_docker/build.sh                                # all packages (M2M_MODE=1; 2 = sea)
./pi_docker/build.sh --packages-select guidance_system
```
* Emulation is slow, mainly the first `px4_msgs` build. `pi_out/build` is kept, so later
  builds only recompile what changed.
* Copy the result to the Pi (stop the launch first), then run section 12 again if
  `time_synchro_gps_sys` or `px4_msgs` was rebuilt:
  ```bash
  rsync -a --delete pi_out/install/ pi@<pi-address>:/home/pi/MareaUav/vision_dashing_ws/install/
  ```
  Only do this after a full build: `--delete` removes packages that are not in `pi_out`.
* The PC and the Pi must use the same source commit, and the Pi's ROS packages should be up
  to date (`sudo apt upgrade`).

## 12. GPS clock: `time_synchro_gps_sys` (after every build of it)
> **⚠ Before flying, after any Pi-in-the-loop session:** comment out the `server <pc-ip>`
> line in the Pi's `/etc/chrony/chrony.conf` and restart chrony. Left in, the Pi follows
> the PC's clock instead of only the GPS time sync.
> ```bash
> sudo sed -i -E 's/^([[:space:]]*server[[:space:]])/# \1/' /etc/chrony/chrony.conf
> sudo systemctl restart chrony
> ```
> `mocap_environment.sh` and `hw_environment.sh` print a warning while the line is active.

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
