# Flying in the mocap lab (M2M_MODE=1)

Set up the Pi ([pi_setup.md](pi_setup.md)) and the Pixracer ([px4_setup.md](px4_setup.md)) first.

## 1. Motive (OptiTrack PC)
* **Up Axis = Z** (Motive's default is Y; `mocap_px4_bridge`'s axis conversion assumes Z).
* Rigid bodies: **drone = Streaming ID 7**, **pad = 8** (`mocap_optitrack/config/mocap.yaml`,
  single digit). Create the drone's rigid body with the drone **level and nose forward**:
  a body created tilted gives PX4 a wrong attitude (we had roll ≈ 178° once) and it rejects
  the data.
* Streaming: Broadcast Frame Data on, **Local Interface = the adapter on the Pi's network**
  (not loopback; Motive often switches it back after a restart), multicast
  `239.255.42.99`, data port 1511, command port 1510.
* **Frame rate ~30 Hz** (20-30 Hz is plenty for the EKF; more only loads the serial link and
  raised the delay).
* The ground plane must be the floor (z = 0): the drone-centre correction assumes it.

## 2. Geometry and safety parameters
| What | Where | Value |
|---|---|---|
| Drone centre above the floor | `mocap_px4_bridge/config/params.yaml` `drone_center_z_ned_m` | measured on the drone, negative (NED) |
| Landing gear below the centre | `common/params/landing_mocap.yaml` `LANDING_GEAR_BELOW_CENTER_M` | the same distance, positive |
| Camera / sonar below the centre | `landing_mocap.yaml` `CAMERA_/SONAR_TO_DRONE_CENTER_Z_M` | 0.075 |
| Sonar valid range | `ultrasonic_sensor/config/ultrasonic.yaml` | 0.21 - 0.38 m |
| Lab polygon, ceiling 2.9 m | `mocap_boundaries_check/config/mocap_boundaries.yaml` | breach or position stale > 0.3 s while armed -> LAND |
The bridge measures the rigid-body-to-centre offset on the **first mocap sample**: the drone
must stand **level on the floor** when the mocap node starts.

## 3. Missions (`common/lists/`, see its README)
* `list_mocap.txt`: take off, fly straight to the landing start point, land on the pad.
  The move is absolute: set `x`, `y` to the pad position + 0.8 m towards the take-off side
  (ENU, mocap frame).
* `list_mocap_home.txt`: no pad: take off, go to (0, 0, 2 m), land below (platform=0).

## 4. Procedure
> **⚠ Before flying, after any Pi-in-the-loop session:** comment out the `server <pc-ip>`
> line in the Pi's `/etc/chrony/chrony.conf` and restart chrony. Left in, the Pi follows
> the PC's clock instead of only the GPS time sync.
> ```bash
> sudo sed -i -E 's/^([[:space:]]*server[[:space:]])/# \1/' /etc/chrony/chrony.conf
> sudo systemctl restart chrony
> ```
> `mocap_environment.sh` and `hw_environment.sh` print a warning while the line is active.

1. Pi on, battery in, drone level on the floor, RC transmitter on, USB unplugged.
   On lab days: `sudo timedatectl set-ntp false` (GPS is the only clock source).
2. In a terminal on the Pi:
   ```bash
   cd ~/MareaUav/vision_dashing_ws && source mocap_environment.sh
   ros2 launch load_nodes ros2_mocap.launch.py mission_list:=list_mocap.txt bag_prefix:=calm
   ```
   Useful arguments: `record:=false`, `bag_dir:=...`, `agent_baud:=2000000` (default),
   `mocap_after_gps_sync_s:=2.0`, `start_camera:=false`.
3. Wait for: `System time updated from GPS` and the GPS sync exiting, then `mocap_node`
   starting (~2 s later), then the bridge's `drone centre offset: ...` line.
4. Pre-flight checks (second terminal, `source mocap_environment.sh`):
   ```bash
   ros2 topic hz /splash/fmu/in/vehicle_visual_odometry        # steady ~30 Hz
   ros2 topic echo /splash/fmu/in/vehicle_visual_odometry --once --field position   # z ≈ drone_center_z_ned_m on the floor
   ros2 topic echo /splash/fmu/out/estimator_status_flags --field cs_ev_pos           # stays true
   ros2 topic echo /splash/fmu/out/manual_control_setpoint --field aux2 --qos-depth 1 --qos-reliability best_effort
   ```
   The executioner prints `[READY] not ready: <reason>` until everything is fresh
   (fusion, pad, setpoints); `/splash/mission/ready` must stay true, not flicker.
5. Arm (Position mode, props on, everyone clear), switch "offboard allowed" (AUX1) on:
   px4_bridge requests offboard once and the mission runs.
6. Mode switch (channel 5): Hold pauses the mission, Land lands (latched until disarm);
   PX4's own flight-mode and kill switches always work without the Pi.
7. After landing: Ctrl+C once and wait (the recorder writes `metadata.yaml` last), then
   analyse: `python3 scripts/analysis/analyze_run.py ~/marea_bags/<bag>`.

## 5. What the launch starts
`MicroXRCEAgent` (serial, 2 Mbaud), `time_synchro_gps_sys` (clock + global origin, exits),
then `mocap_optitrack`, `mocap_px4_bridge` (drone pose -> PX4, centre correction),
`mocap_pad_bridge` (pad pose -> pad sea-state topics), `v4l2_camera` (greyscale) +
`apriltag2_node`, `ultrasonic_sensor`, `px4_bridge`, guidance (`safety_handler`,
`executioner`, `autom_node`), `spa_predictor`, `heave_estimator`, `mocap_boundaries_check`
and the bag recorder. Rescue and payload nodes are disabled.
