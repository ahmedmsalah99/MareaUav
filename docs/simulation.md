# Simulation (PX4 SITL + Gazebo Classic, ROS 2 Humble)

Two modes:
* **Plain sim** (`M2M_MODE=0`): PX4 with GPS, the pad moved by the boat bag.
* **Mocap sim** (`M2M_MODE=3`): Gazebo flown like the mocap lab: the `landingplat` plugin
  publishes fake OptiTrack poses (`/splash/mocap/<model>/pose`), PX4 fuses them as external
  vision, same nodes and missions as the lab.

## 1. PC setup (once, in this order)
1. **Ubuntu 22.04** (desktop).
2. **ROS 2 Humble:** the same commands as [pi_setup.md](pi_setup.md#5-ros-2-humble), but
   install `ros-humble-desktop ros-dev-tools` instead of `ros-humble-ros-base`.
3. **ROS 2 packages:**
   ```bash
   sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-topic-tools \
                       ros-humble-rosbag2-storage-default-plugins
   ```
4. **Our code** (full clone, with the `px4_msgs` submodule):
   ```bash
   cd ~
   git clone --recursive -b humble_full_merge_heave_est https://github.com/ahmedmsalah99/MareaUav.git
   ```
5. **AprilTag library:** 3.0.x built from source, **not** `ros-humble-apriltag`: see
   [pi_setup.md](pi_setup.md) section 6 (same commands on the PC).
6. **Micro XRCE-DDS Agent v2.4.2:** as in [pi_setup.md](pi_setup.md#7-libraries-our-packages-need)
   (plain `make` is fine on the PC).
7. **PX4 v1.16.1 with Gazebo Classic:**
   ```bash
   cd ~
   git clone --recursive https://github.com/PX4/PX4-Autopilot.git -b v1.16.1
   bash ./PX4-Autopilot/Tools/setup/ubuntu.sh      # PX4 toolchain + Gazebo Classic; log out/in after
   ```
   Copy our models and worlds over PX4's Gazebo Classic ones:
   `MareaUav/Firmware/models/*` -> `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/`,
   `MareaUav/Firmware/worlds/*` -> `.../sitl_gazebo-classic/worlds/`.
   Worlds: **`iris`** for plain sim, **`iris_mocap`** for mocap sim. PX4 only builds `make`
   targets for worlds in its list, so register a new world once: in
   `PX4-Autopilot/src/modules/simulation/simulator_mavlink/sitl_targets_gazebo-classic.cmake`
   add its name to the `set(worlds ...)` list (e.g. `iris_mocap`), then
   `make px4_sitl gazebo-classic_iris__iris_mocap` (`make clean` once if the target is not
   found). Gazebo reads the worlds and models in PX4's
   `Tools/simulation/gazebo-classic/sitl_gazebo-classic/` folders: edit or re-copy them there.
   Spawn the drone clear of the boat hull (the hull has a collision mesh). After changing the iris
   `.jinja` model, rebuild the SITL target (the `.sdf` is generated from it); its legs must
   match `LANDING_GEAR_BELOW_CENTER_M` in the sim landing files.
8. **QGroundControl** (AppImage from the QGroundControl site).
9. **Analysis tools:** `pip install numpy matplotlib pyyaml rosbags` (see
   [../scripts/analysis/README.md](../scripts/analysis/README.md)).
10. **Build the workspace:**
    ```bash
    cd ~/MareaUav/vision_dashing_ws
    export M2M_MODE=0          # or 3; build-time: sim sonar driver (0 and 3 build the same)
    source /opt/ros/humble/setup.bash
    colcon build
    ```
    The Gazebo plugins (`landingplat`, `payload`) are built here. Each installs an
    environment hook (`plugins/*/env-hooks/*.dsv.in`), so sourcing the workspace's
    `install/setup.bash` (the environment scripts do it) prepends their `lib` folders to
    `GAZEBO_PLUGIN_PATH`: source it in the terminal that starts Gazebo.
    Rebuild a package after editing its yaml, launch or mission files: the installed
    copies are what the nodes read.

## 2. Run
Environment files (source in **every** terminal, including the PX4/Gazebo one):
`sim_environment.sh` (M2M_MODE=0) or `mocap_sim_env.sh` (M2M_MODE=3). They also export
`PX4_UXRCE_DDS_NS=splash`, so PX4 SITL's topics are `/splash/fmu/...`.

### PX4 parameters: one file per mode
Mocap sim needs PX4 on vision instead of GPS. Load a parameter file in QGroundControl
(Vehicle Setup > Parameters > Tools > **Load from file...**, then reboot the vehicle), so
switching back is one click too:
* mocap sim / mocap lab: `src/load_nodes/px4/mocap_ekf2_qgc.params`
* back to plain sim (GPS): `src/load_nodes/px4/gps_ekf2_qgc.params`

SITL keeps parameters between runs, so after a mocap-sim session load the GPS file before
running plain sim again.

### Mocap sim
1. Load `mocap_ekf2_qgc.params` (above), once.
2. Terminal 1 (agent): `source vision_dashing_ws/mocap_sim_env.sh && MicroXRCEAgent udp4 -p 8888`
3. Terminal 2 (PX4 + Gazebo): `source vision_dashing_ws/mocap_sim_env.sh`, then in
   `PX4-Autopilot`: `make px4_sitl gazebo-classic_iris__iris_mocap`
4. Terminal 3 (our nodes): `source vision_dashing_ws/mocap_sim_env.sh && ros2 launch load_nodes ros2_sim_mocap.launch.py`
   (mission: `list_mocap.txt`; the GPS time sync is not started in sim).
5. Terminal 4 (arm and switch to offboard; waits until PX4 confirms both):
   `python3 vision_dashing_ws/src/px4_bridge/scripts/offboard_arm.py`

### Plain sim
1. Load `gps_ekf2_qgc.params` if the last session was mocap sim.
2. Terminal 1: `source vision_dashing_ws/sim_environment.sh && MicroXRCEAgent udp4 -p 8888`
3. Terminal 2: `source vision_dashing_ws/sim_environment.sh`, then in `PX4-Autopilot`:
   `make px4_sitl gazebo-classic_iris__iris`
4. Terminal 3: `source vision_dashing_ws/sim_environment.sh && ros2 launch load_nodes ros2_sim.launch.py`
5. Terminal 4: the boat bag for the pad motion (see below), `ros2 bag play tarmem/SImSeaStates/<bag>`.
6. Terminal 5 (arm and switch to offboard): `python3 vision_dashing_ws/src/px4_bridge/scripts/offboard_arm.py`

### Boat bags (pad motion in plain sim)
The pad replays a recorded boat (ULISSE) motion: `landingplat` integrates the bag's body
velocities and angular rates. Bags in `tarmem/SImSeaStates/`:

| Bag | Sea state | Boat motion |
|---|---|---|
| `ulisse_rosbag2_holding_SS1_humble` | SS1 (calm) | as recorded (the boat moves, it is not holding position) |
| `ulisse_rosbag2_holding_SS2_humble` | SS2 (rougher) | as recorded |
| `ulisse_rosbag2_holding_SS2_humble_scaled` | SS2 | boat travels at 10 % of the recorded speed, heave x50 (after a +0.002 m/s bias fix), roll/pitch rates x2, yaw as recorded |
| `ulisse_rosbag2_holding_SS2_humble_scaled2` | SS2 | as `_scaled` but heave x10 |

#### How the bags were made
Both scripts need the `rosbags` Python package (`pip install rosbags`), no ROS sourcing.

**Jazzy -> Humble** (`_humble`): the bags were recorded on ROS 2 Jazzy, whose bag format
Humble can't read. The script rewrites the metadata/storage for Humble and copies the
messages unchanged:
```bash
python3 scripts/convert_bag_jazzy_to_humble.py <jazzy_bag> <humble_bag>     # output must not exist
```

**Scaling** (`_scaled`, `_scaled2`): `scripts/scale_bag_rates.py` multiplies chosen motion
fields of the boat messages and leaves everything else as recorded
(`--list-fields` = dry run). `--bias-heave-vel` is added to the heave velocity before
`--scale-heave-vel`, to cancel the recording's small constant offset that otherwise turns
into a growing drift once scaled. The commands that made the current bags (factors recovered
from the bags):
```bash
cd tarmem/SImSeaStates
python3 ../../scripts/scale_bag_rates.py ulisse_rosbag2_holding_SS2_humble ulisse_rosbag2_holding_SS2_humble_scaled \
    --scale-x-vel 0.1 --scale-y-vel 0.1 --bias-heave-vel 0.002 --scale-heave-vel 50 \
    --scale-roll-rate 2 --scale-pitch-rate 2
python3 ../../scripts/scale_bag_rates.py ulisse_rosbag2_holding_SS2_humble ulisse_rosbag2_holding_SS2_humble_scaled2 \
    --scale-x-vel 0.1 --scale-y-vel 0.1 --bias-heave-vel 0.002 --scale-heave-vel 10 \
    --scale-roll-rate 2 --scale-pitch-rate 2
```
`--scale-roll-rate` / `--scale-pitch-rate` also scale the roll / pitch **angles** by the same
factor (the sim pad integrates the rates, SPA reads the angles; they must agree). The current
`_scaled` / `_scaled2` bags were made before that: **re-make them with the commands above**,
otherwise the pad moves twice as much as SPA sees.
When you make a new one, add its command here so it can be reproduced.

To see the motion a bag really produces, run a sim with it and look at `pad_motion.pdf`
(heave/roll/pitch std and peak frequency) from `analyze_run.py`.

## 3. Analysis
Every launch records a bag (`record:=false` to skip); see
[../scripts/analysis/README.md](../scripts/analysis/README.md).
