# ultrasonic_sensor

Height of the drone above the pad from an HC-SR04 (real drone, GPIO via wiringPi) or the
Gazebo ray sensor (sim). Node: `ultrasonic_sensor_node_Mocap2mav` (`src/mainMocap2mav.cpp`),
started by every experiment launch.

```bash
ros2 run ultrasonic_sensor ultrasonic_sensor_node_Mocap2mav --ros-args \
  --params-file install/ultrasonic_sensor/share/ultrasonic_sensor/config/ultrasonic.yaml
```

The driver is chosen at **build time** from `M2M_MODE`: 0/3 -> sim (`source/UltrasonicSensorSim.cpp`),
1/2 -> real (`source/UltrasonicSensorReal.cpp`, needs wiringPi). Build on the Pi with `M2M_MODE=1`.

## Topics
| Topic | Type | |
|---|---|---|
| `UltrasonicSensor/platform` (out) | `ultrasonic_sensor/UltrasonicMsg` | filtered height, vertical speed, `is_valid` (used by the guidance) |
| `UltrasonicSensor/raw` (out) | `sensor_msgs/Range` | every raw reading, NaN = no valid echo (analysis) |
| `ultrasonic/sonar` (in, sim only) | `sensor_msgs/Range` | Gazebo ray, relayed from `/splash/laser/sonar` |

## Parameters (`config/ultrasonic.yaml` real, `config/ultrasonic_sim.yaml` sim)
`min_range_m`, `max_range_m`: **0.21-0.38 m** in both (the real sensor's reliable window,
bench-tested); readings outside are invalid and not filtered.

## Behaviour
20 Hz (the HC-SR04 needs ~50-60 ms between pings); every GPIO wait is bounded (the loop
never freezes); median of the last 3 valid readings, then a 1-D Kalman filter; `is_valid`
stays true through dropouts < 0.25 s, then the guidance falls back to the camera height.
Analyse a sonar bench test with `scripts/analysis/analyze_run.py` (`sonar_timing.pdf`,
`sonar_calibration.pdf`).
