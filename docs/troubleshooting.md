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

## AprilTag finds no tags on the Pi, but does on the PC (`decimate`)

`decimate` (in `cfg/apriltag_<sim|mocap|hw>.yaml`) is how much the image is shrunk before
the library looks for tag outlines: `1.0` = full size, `2.0` = half size in each direction.

| file | used by | `decimate` |
|---|---|---|
| `apriltag_sim.yaml` | sim, sim mocap, Pi-in-the-loop | `2.0` |
| `apriltag_mocap.yaml`, `apriltag_hw.yaml` | lab and drone | `2.0` |

**Why `0.0` failed.** The smallest tag width the library accepts is computed as
(AprilTag 3.0.0, `apriltag_quad_thresh.c`):
```c
min_tag_width /= td->quad_decimate;      // int /= float; 8 for 36h11
if (min_tag_width < 3) min_tag_width = 3;
```
With `0.0` the division gives infinity, and converting infinity to `int` is undefined in C:

| CPU | result | effect |
|---|---|---|
| x86 (PC) | most negative int, then raised to 3 | tags found |
| ARM (Pi) | largest int | every tag is "too small": nothing found |

So the same code and config worked on the PC and found nothing on the Pi. The lab and drone
configs use `2.0`, so the Pi had never run `0.0` before Pi-in-the-loop. Reproduced under
arm64 emulation: `0.0` found 0 of 12 test tags, `1.0` found 12 of 12. **Never set `0`.**

**Why `1.0` detects.** 8 / 1 = 8 pixels, a normal limit on both CPUs, and the image is used
at full size (what `0.0` did by accident on the PC).

**Why `1.0` was still not enough (gaps).** At full size the Pi was too slow: in one
Pi-in-the-loop run it processed only about 1.7 frames a second (detection took 135 to
600 ms), with gaps of up to 2.7 s. Guidance treats the pad as lost after 1 s without a
detection, so it kept giving up the descent and climbing.

**Why `2.0` works.** The outline search runs on an image with a quarter of the pixels, so
detection is much faster and the gaps no longer upset the landing (confirmed on the Pi, with
`record:=false`, which also takes load off it). The price is that small or far tags are
seen less well.
