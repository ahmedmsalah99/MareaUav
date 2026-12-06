# MareaUav

Autonomous landing of a quadrotor on a moving (heaving, rolling) platform with an
AprilTag vision system and an ultrasonic sensor, plus search/payload tasks. ROS 2 Humble,
PX4 v1.16.1 (uXRCE-DDS), Gazebo Classic for simulation, a Raspberry Pi 3 + Pixracer on the
real drone, OptiTrack motion capture in the lab.

## Documentation
Start at **[docs/README.md](docs/README.md)**:
* [Raspberry Pi setup](docs/pi_setup.md): network, ROS 2, agent, building, GPS clock
* [PX4 / Pixracer setup](docs/px4_setup.md): custom firmware, `extras.txt`, parameters, RAM, recovery
* [Flying in the mocap lab](docs/mocap_lab.md): Motive, procedure, pre-flight checks
* [Simulation](docs/simulation.md): build and run plain sim and mocap sim
* [Troubleshooting](docs/troubleshooting.md)
* [Recording and analysis](scripts/analysis/README.md): bags, figures, metrics, multi-run tables
* [Mission files](vision_dashing_ws/src/common/lists/README.txt)

## Repository layout
| Path | Content |
|---|---|
| `vision_dashing_ws/` | ROS 2 workspace (all our packages) and the environment scripts |
| `vision_dashing_ws/src/guidance_system` | executioner (missions), automatic (landing state machine), safety |
| `vision_dashing_ws/src/px4_bridge` | PX4 <-> ROS 2 glue: setpoints, offboard heartbeat, RC/safety logic |
| `vision_dashing_ws/src/apriltag2_node` | pad detection (camera -> `platform_center`) |
| `vision_dashing_ws/src/ultrasonic_sensor` | HC-SR04 height (real) / Gazebo ray (sim) |
| `vision_dashing_ws/src/spa_predictor`, `heave_estimator` | pad attitude / heave estimation and prediction |
| `vision_dashing_ws/src/mocap_packages` | OptiTrack client, mocap -> PX4 bridge, pad bridge |
| `vision_dashing_ws/src/mocap_boundaries_check` | lab boundary safety (LAND on breach) |
| `vision_dashing_ws/src/time_synchro_gps_sys` | Pi clock and PX4 origin from GPS |
| `vision_dashing_ws/src/load_nodes` | launch files, recording, PX4 helper files (`px4/`) |
| `vision_dashing_ws/src/common` | shared code, landing parameters (`params/`), missions (`lists/`) |
| `Firmware/` | our Gazebo models and worlds (copied into PX4's sitl_gazebo-classic) |
| `scripts/analysis/` | bag analysis (figures, metrics, comparisons) |
| `tarmem/` | recorded boat motion, replayed as the pad in plain sim |

## Run modes (`M2M_MODE`)
`0` simulation, `1` mocap lab (real drone), `2` real/sea, `3` mocap in simulation.
Exported by the environment scripts in `vision_dashing_ws/`:
`sim_environment.sh` (0), `mocap_environment.sh` (1, on the Pi), `mocap_sim_env.sh` (3).
It is also read at **build time** (sonar driver), so build with the right mode.

## Quick start
```bash
# mocap lab, on the Pi
cd vision_dashing_ws && source mocap_environment.sh
ros2 launch load_nodes ros2_mocap.launch.py mission_list:=list_mocap.txt

# mocap sim, on the PC (PX4 SITL + agent running, see docs/simulation.md)
cd vision_dashing_ws && source mocap_sim_env.sh
ros2 launch load_nodes ros2_sim_mocap.launch.py

# analyse the recorded run
python3 scripts/analysis/analyze_run.py ~/marea_bags/<bag>
```
