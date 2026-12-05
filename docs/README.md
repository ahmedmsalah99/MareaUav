# MareaUav documentation

| Guide | What it covers |
|---|---|
| [pi_setup.md](pi_setup.md) | Raspberry Pi: OS, network (Wi-Fi, `pi.local`, Tailscale), ROS 2, Micro XRCE-DDS Agent, building the workspace, GPS clock (setcap/ldconfig), keeping the Pi light |
| [px4_setup.md](px4_setup.md) | Pixracer / PX4 v1.16.1: custom firmware (DDS topics, rate cap), SD-card `extras.txt`, parameters (mocap EKF, failsafes, RC), RAM limits, recovery |
| [mocap_lab.md](mocap_lab.md) | Motive, the flight procedure in the lab, missions, pre-flight checks |
| [simulation.md](simulation.md) | Building PX4 SITL + Gazebo Classic, plain sim and mocap sim, running a mission |
| [troubleshooting.md](troubleshooting.md) | Everything that went wrong so far, with the symptom, the cause and the fix |
| [../scripts/analysis/README.md](../scripts/analysis/README.md) | Recording bags, analysing a run, comparing runs (figures, metrics, tables) |
| [../vision_dashing_ws/src/common/lists/README.txt](../vision_dashing_ws/src/common/lists/README.txt) | Mission files |

## The system in one picture

```
 Motive (OptiTrack PC) --NatNet/Wi-Fi--> Pi: mocap_optitrack --> /splash/drone/pose, /splash/pad/pose
                                              mocap_px4_bridge --> /splash/fmu/in/vehicle_visual_odometry
 Pi camera --> apriltag2_node --> platform_center (pad seen from the drone)
 HC-SR04 --> ultrasonic_sensor --> UltrasonicSensor/platform (height above the pad, 0.21-0.38 m)
 guidance_system (exec, automatic = landing state machine, safety) --> local_position_sp
 px4_bridge --> /splash/fmu/in/trajectory_setpoint + offboard heartbeat, safety (RC switches, LAND latch)
 MicroXRCEAgent (Pi) <==serial 2 Mbaud==> uxrce_dds_client (Pixracer TELEM2) --> PX4 EKF2 + controllers
```

Everything of ours lives under the ROS 2 namespace `/splash` (PX4's DDS topics too). The run mode
is the environment variable `M2M_MODE`: `0` sim, `1` mocap lab, `2` real/sea, `3` mocap in sim.
