# PX4 / Pixracer setup (PX4 v1.16.1, `px4_fmu-v4`)

## 1. Ports and links
| Pixracer port | Used for | Setting |
|---|---|---|
| TELEM2 (`/dev/ttyS2`) | uXRCE-DDS link to the Pi (2 Mbaud) | `UXRCE_DDS_CFG` = TELEM2, started again by `extras.txt` |
| TELEM1 | telemetry radio to QGC | `MAV_0_CONFIG` = TELEM1, `MAV_0_MODE` = Minimal (saves CPU/RAM) |
| GPS1 (`/dev/ttyS3`) | GPS (clock sync, sea) | `GPS_1_CONFIG` = GPS1 |
| USB | QGC / console / flashing | automatic; unplug it for flights (it costs ~10 KB RAM) |
`MAV_1_CONFIG` and `MAV_2_CONFIG` = Disabled. No MAVLink instance may sit on the DDS port.

## 2. Custom firmware
The default firmware sends too many DDS topics for the Pixracer's RAM and for the serial
link. Build our own from `PX4-Autopilot` at tag `v1.16.1`:

### DDS topics: `src/modules/uxrce_dds_client/dds_topics.yaml`
Keep PX4's own entries at the top of the file (e.g. `register_ext_component`) and use:
```yaml
publications:
  - topic: /fmu/out/vehicle_odometry
    type: px4_msgs::msg::VehicleOdometry
  - topic: /fmu/out/vehicle_status
    type: px4_msgs::msg::VehicleStatus          # appears as /fmu/out/vehicle_status_v1 (versioned)
  - topic: /fmu/out/vehicle_control_mode
    type: px4_msgs::msg::VehicleControlMode
  - topic: /fmu/out/vehicle_land_detected
    type: px4_msgs::msg::VehicleLandDetected
  - topic: /fmu/out/estimator_status_flags
    type: px4_msgs::msg::EstimatorStatusFlags
  - topic: /fmu/out/manual_control_setpoint
    type: px4_msgs::msg::ManualControlSetpoint  # RC switches (aux1/aux2) for px4_bridge
  - topic: /fmu/out/vehicle_command_ack
    type: px4_msgs::msg::VehicleCommandAck
  - topic: /fmu/out/sensor_combined
    type: px4_msgs::msg::SensorCombined
  - topic: /fmu/out/battery_status
    type: px4_msgs::msg::BatteryStatus
  - topic: /fmu/out/sensor_gps
    type: px4_msgs::msg::SensorGps              # GPS time for time_synchro_gps_sys
  - topic: /fmu/out/vehicle_gps_position
    type: px4_msgs::msg::SensorGps

subscriptions:
  - topic: /fmu/in/offboard_control_mode
    type: px4_msgs::msg::OffboardControlMode
  - topic: /fmu/in/trajectory_setpoint
    type: px4_msgs::msg::TrajectorySetpoint
  - topic: /fmu/in/vehicle_command
    type: px4_msgs::msg::VehicleCommand
  - topic: /fmu/in/vehicle_visual_odometry
    type: px4_msgs::msg::VehicleOdometry
```
Not needed (removed): `vehicle_attitude` (the attitude is in `vehicle_odometry`),
`rc_channels`, `vehicle_attitude_setpoint`. v1.16 has **no per-topic `rate_limit`**.

### Rate cap for every topic
The client subscribes each topic with `orb_set_interval(..., UXRCE_DEFAULT_POLL_RATE)`
(`dds_topics.h.em`). Find the define (`grep -rn UXRCE_DEFAULT_POLL_RATE src/modules/uxrce_dds_client/`)
and set it to **33** [ms] = max ~30 Hz per topic. This divides the PX4->Pi traffic of the
fast topics (`sensor_combined`, `vehicle_odometry`) and keeps the link from queuing.

### Build and flash
```bash
make px4_fmu-v4_default upload      # plug USB in when it waits for the bootloader
```
or QGC > Vehicle Setup > Firmware > Advanced > custom file
`build/px4_fmu-v4_default/px4_fmu-v4_default.px4`. Parameters and calibration are kept.

## 3. SD card: `etc/extras.txt`
Template: `vision_dashing_ws/src/load_nodes/px4/extras.txt`. It restarts the DDS client with
our namespace and baud:
```
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 2000000 -n splash
```
The baud must equal the launch's `agent_baud` (default 2000000). 921600 is too slow for our
topics (mocap arrived at 1 Hz); 1500000 also saturated; 3000000 broke the link.

## 4. Parameters
### Mocap (EKF2 on vision, no GPS/baro/mag)
Load `vision_dashing_ws/src/load_nodes/px4/mocap_ekf2_qgc.params` in QGroundControl
(Vehicle Setup > Parameters > Tools > Load from file..., reboot). `gps_ekf2_qgc.params`
switches back to GPS. (`mocap_ekf2.params` has the same values as console commands, with
the reason for each.) Key values: `EKF2_EV_CTRL` 11, `EKF2_HGT_REF` 3 (vision),
`EKF2_GPS_CTRL` 0, `EKF2_BARO_CTRL` 0, `EKF2_RNG_CTRL` 0, `EKF2_MAG_TYPE` 5,
`EKF2_EV_NOISE_MD` 1, `COM_ARM_WO_GPS` 1.
* `EKF2_EV_DELAY`: the mocap sample age seen by PX4 (`listener vehicle_visual_odometry`,
  "x s ago"); we used ~100 ms on the real link. It must match the real delay, not be 0.
* Failsafes in that file are aggressive: `COM_OF_LOSS_T` 0.2 s and `COM_OBC_LOSS_T` 0.05 s.
  With a 30 Hz link a few lost messages trigger them; 0.5 s / 1.0 s are safer.
* Do **not** also set `EKF2_EV_POS_X/Y/Z`: the drone-centre offset is already applied in
  `mocap_px4_bridge` (`drone_center_z_ned_m`).

### RC and safety
| Parameter | Value | Why |
|---|---|---|
| `RC_MAP_AUX1` | the "offboard allowed" switch channel | px4_bridge starts offboard only when it is on |
| `RC_MAP_AUX2` | 5 (the mode switch) | px4_bridge: -1 Manual, 0 Hold, +1 Land |
| `RC_MAP_OFFB_SW` | 0 | PX4 must not enter offboard by itself |
| `RC_MAP_KILL_SW`, `RC_MAP_FLTMODE` | your switches | last line of safety, works without the Pi |
| `COM_OBL_RC_ACT` | 4 (Land) | offboard lost -> land |

Check the switches: `ros2 topic echo /splash/fmu/out/manual_control_setpoint --field aux2`.

### Load and RAM
`IMU_GYRO_RATEMAX` 400, `MAV_0_MODE` Minimal (`MAV_0_RATE` ~1200 B/s), one EKF instance.

## 5. RAM on the Pixracer
The Pixracer has ~223 KB RAM and v1.16 + DDS uses ~95 % of it; failures look random
(parameters don't load, console doesn't open, DDS drops). Check with `free` in the console:
aim for ≥ ~10 KB free and a largest block ≥ 5 KB while fusing.
* Don't run `top` (use `top once`, `uorb top -1`) or `dmesg`: they can take the last memory
  and freeze the board until a **full** power cycle (battery and USB).
* Open the console over the radio, not USB, when measuring flight conditions:
  `python Tools/mavlink_shell.py /dev/ttyUSB0 --baudrate 57600` (USB: `/dev/ttyACM0`, close QGC first).

### Recovery when nothing connects
1. Full power off (battery + USB), Pi off, USB only, QGC closed, try again.
2. Reflash (the bootloader doesn't need PX4's RAM): `make px4_fmu-v4_default upload`.
3. Still no parameters/console: the DDS client from `extras.txt` eats the memory at boot.
   In the console: `mv /fs/microsd/etc/extras.txt /fs/microsd/etc/extras.off`, reboot, fix,
   rename back. If even the console is dead, flash a temporary build with
   `CONFIG_MODULES_UXRCE_DDS_CLIENT=n`, rename the file, then flash the normal one again.

## 6. Checks from the console
| Command | Shows |
|---|---|
| `uxrce_dds_client status` | link to the Pi |
| `listener vehicle_visual_odometry` | mocap arrives? its age ("x s ago") |
| `listener estimator_status_flags` | `cs_ev_pos`, `cs_ev_hgt`, `cs_ev_yaw` = fusing |
| `uorb top -1` | rate of each topic (mocap should be ~30 Hz, not 1 Hz) |
| `free` | RAM |
| `lps33hw status`, `listener sensor_baro` | barometer works (pressure changes when lifted) |
