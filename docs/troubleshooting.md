# Troubleshooting (what went wrong so far, and the fix)

## PX4 not fusing mocap
Check in this order (each step tells where the chain breaks):
1. `ros2 topic hz /splash/drone/pose`: nothing -> Motive/network (see below).
2. `ros2 topic hz /splash/fmu/in/vehicle_visual_odometry`: nothing -> `mocap_px4_bridge` not running.
3. PX4 console `listener vehicle_visual_odometry`: "never published" -> DDS link; an age of
   seconds -> timestamps (below); `uorb top -1` shows its rate (needs ~30 Hz).
4. `listener estimator_status_flags`: `cs_ev_pos` 0 with fresh data -> orientation (Motive
   rigid body not level / Up Axis not Z) or EKF parameters (`mocap_ekf2.params` reset by a reflash?).

### Mocap samples stale by 30 s, 790 s ...
`mocap_optitrack` converts Motive's clock to the Pi's with an offset learned at its first
samples and never increased. When `time_synchro_gps_sys` moved the Pi clock forward later,
every pose was stamped in the past by the jump and PX4 dropped them all. Rebooting PX4
doesn't help; restarting the launch did. Fixed: the mocap launch starts `mocap_optitrack`
only after the GPS sync has exited (+`mocap_after_gps_sync_s`). Keep NTP off on lab days.

### Mocap reaches PX4 at 1 Hz / delay grows / fusion flickers
The serial link is saturated. 921600 baud was too slow; use **2000000** on both sides
(`extras.txt` and `agent_baud`), the trimmed `dds_topics.yaml`, `UXRCE_DEFAULT_POLL_RATE` 20,
and Motive at ~30 Hz. Also check the Pi isn't overloaded (`top`): system updates, a second
leftover `MicroXRCEAgent`, or the rescue node.

### "Out of MoCap boundaries: requesting LAND" while inside
The boundary check uses PX4's `vehicle_odometry`. When PX4 isn't fusing, that position is
NaN or drifting, and NaN counts as outside. It is a consequence of the fusion problem.

## No `/splash/drone/pose`
Motive streaming to the wrong Local Interface (most common after a Motive restart), Pi on
another Wi-Fi (`ip -4 addr`), or wrong rigid-body ID. `sudo tcpdump -i any udp port 1511 -c 5`
shows whether the packets reach the Pi.

## Pixracer: parameters don't load, console doesn't open, random failures
RAM (see [px4_setup.md](px4_setup.md#5-ram-on-the-pixracer)): trim DDS topics, MAVLink
radio in Minimal, never `top`/`dmesg`. If QGC freezes: close it, unplug/replug the Pixracer,
wait for the boot, reconnect. Still stuck: full power cycle, then reflash with QGC.

## `ros2 topic echo` "not published" / shows old values
`manual_control_setpoint` exists only while the RC transmitter is on (and `aux1/aux2` need
`RC_MAP_AUX1/2`). Echo lags on the Pi: use `--field`, `--qos-depth 1`, `--qos-reliability best_effort`.

## UXRCE re-subscribes again and again after restarting the launch
Causes seen so far:
* **Baud too high:** at 3000000 the link breaks and the client keeps re-creating the
  session. Use 2000000 on both sides (`extras.txt` and `agent_baud`).
* An old agent still holds the serial port, or PX4 can't recreate the session (RAM).
`pkill -f MicroXRCEAgent`, check `pgrep -a MicroXRCEAgent` is empty, reboot the Pixracer
(QGC > Parameters > Tools > Reboot Vehicle), start again.

## `time_synchro_gps_sys`: `librclcpp.so: cannot open shared object file`
The binary has `cap_sys_time`, so `LD_LIBRARY_PATH` is ignored: run `./pi_time_sync_setup.sh`
(again after every rebuild). Without a GPS fix the node never finishes and keeps sending
the origin command at 10 Hz (and the mocap node never starts).

## `Fatal: Landing parameter errors: ... top level must be sections (a map)`
The installed `landing_<mode>.yaml` (`install/guidance_system/share/guidance_system/params/`)
is empty or broken while `src/common/params/` is fine. Copy it over
(`cp src/common/params/landing_*.yaml install/guidance_system/share/guidance_system/params/`)
or rebuild `guidance_system`.

## Arming refused ("Preflight Fail")
QGC's status text (top left) lists the failing checks, or `commander check` in the console.
In Position/Hold/Land PX4 needs a valid position: no fusion -> no arming. Stabilized arms
without it (props off to test).

## Sonar "no valid echo" most of the flight
Expected: the HC-SR04 is valid only between 0.21 and 0.38 m (above: no echo; landed: sonar
0.075 m above the pad). Check the window with `ros2 topic echo /splash/UltrasonicSensor/raw --field range`.

## Gazebo ignores changes to a world or model
* An old `gzserver`/`gzclient` is still running and keeps the old world:
  `pgrep -a gzserver`, then `pkill -9 -f gzserver; pkill -9 -f gzclient`, relaunch.
* An old copy of the model is found first: check `echo $GAZEBO_MODEL_PATH` and
  `ls ~/.gazebo/models` (rename stale `iris` / `Landing_Site` copies).
* Old SITL build files: `make clean` in `PX4-Autopilot`, then `make px4_sitl gazebo-classic_iris__<world>`.
* You edited the repo copy (`MareaUav/Firmware/`) instead of PX4's
  (`Tools/simulation/gazebo-classic/sitl_gazebo-classic/`).
