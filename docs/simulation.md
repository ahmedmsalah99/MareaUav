# Simulation (PX4 SITL + Gazebo Classic, ROS 2 Humble)

Two modes:
* **Plain sim** (`M2M_MODE=0`): PX4 with GPS, the pad moved by the boat bag.
* **Mocap sim** (`M2M_MODE=3`): Gazebo flown like the mocap lab: the `landingplat` plugin
  publishes fake OptiTrack poses (`/splash/mocap/<model>/pose`), PX4 fuses them as external
  vision, same nodes and missions as the lab.

## 1. Build once
### PX4
```bash
git clone --recursive https://github.com/PX4/PX4-Autopilot.git -b v1.16.1
```
Copy our models and worlds over PX4's Gazebo Classic ones:
`Firmware/models/*` -> `PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/`,
`Firmware/worlds/*` -> `.../sitl_gazebo-classic/worlds/`.
The iris model (`models/iris/iris.sdf.jinja`) has our camera, sonar and **landing legs**
(feet 0.165 m below the centre, as the real drone); the worlds spawn it at z = 0.175.
After changing the `.jinja`, rebuild the SITL target (the `.sdf` is generated from it).

### Micro XRCE-DDS Agent
As in [pi_setup.md](pi_setup.md#micro-xrce-dds-agent) (sim uses UDP: `MicroXRCEAgent udp4 -p 8888`).

### Workspace
```bash
cd vision_dashing_ws
export M2M_MODE=0          # or 3; build-time: sim sonar driver (0 and 3 build the same)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```
The Gazebo plugins (`landingplat`, `payload`) are built here; sourcing `install/setup.bash`
adds them to `GAZEBO_PLUGIN_PATH` (env hook).

## 2. Run
Environment files (source in **every** terminal, including the PX4/Gazebo one):
`sim_environment.sh` (M2M_MODE=0) or `mocap_sim_env.sh` (M2M_MODE=3). They also export
`PX4_UXRCE_DDS_NS=splash`, so PX4 SITL's topics are `/splash/fmu/...`.

### Mocap sim
1. PX4 params once (pxh> shell): paste `src/load_nodes/px4/mocap_ekf2.params`, `param save`.
2. Terminal 1 (agent): `source mocap_sim_env.sh && MicroXRCEAgent udp4 -p 8888`
3. Terminal 2 (PX4 + Gazebo): `source vision_dashing_ws/mocap_sim_env.sh`, then in
   `PX4-Autopilot`: `make px4_sitl gazebo-classic_iris__<world>` (the world from
   `Firmware/worlds`, e.g. `iris_DEF_SIM`).
4. Terminal 3 (our nodes): `source mocap_sim_env.sh && ros2 launch load_nodes ros2_sim_mocap.launch.py`
   (mission: `list_mocap.txt`; the GPS time sync is not started in sim).
5. Arm and switch to offboard (QGC or `commander arm` / `commander mode offboard` in pxh>).

### Plain sim
Same with `sim_environment.sh`, `ros2_sim.launch.py`, and the boat bag for the pad motion:
`ros2 bag play tarmem/<folder>`.

## 3. Sim vs real values
| | Sim / mocap sim | Real |
|---|---|---|
| Sonar valid range (`ultrasonic_sim.yaml` / `ultrasonic.yaml`) | 0.21-0.38 m (same window as the real HC-SR04) | 0.21-0.38 m |
| `SENSOR_SWITCH_HEIGHT_M` | 0.38 | 0.38 |
| `LANDING_GEAR_BELOW_CENTER_M` | 0.165 (legs in the model) | 0.15 |
| `drone_center_z_ned_m` | 0 (model origin is the centre) | -0.15 |
The sonar works only in 0.21-0.38 m; above or below it the landing uses the camera height
(`[SENSOR] sonar invalid/stale below 0.38 m: using the camera height` is expected after touchdown).

## 4. Analysis
Every launch records a bag (`record:=false` to skip); see
[../scripts/analysis/README.md](../scripts/analysis/README.md).
