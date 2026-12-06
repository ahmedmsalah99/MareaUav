# px4_bridge

PX4 <-> ROS 2 glue (pure ROS 2, under the `/splash` namespace). Node: `bridge_node`,
started by every experiment launch. Details at the top of `src/bridge_node.cpp`.

## What it does
* `fmu/out/vehicle_odometry` (NED) -> `vision_position_estimate` (ENU) for the guidance.
* `/ulisse/nav_filter/data` -> `nav_pose` (pad pose, lat/lon -> local).
* `local_position_sp` (guidance, ENU) -> `fmu/in/trajectory_setpoint` (NED) and the
  offboard heartbeat `fmu/in/offboard_control_mode` every 50 ms.
* `actual_task` -> `drone_state` (for fsm_raspicam).
* **Safety** (all modes), from `fmu/out/manual_control_setpoint` (`aux2` = RC channel 5,
  `RC_MAP_AUX2`): -1 Manual, 0 Hold (stream paused, Hold requested every 0.5 s),
  +1 Land. **LAND latch** while armed on: mocap boundary breach
  (`mocap_boundaries/input_setpoint`), switch at Land, or PX4 already in Land: heartbeat
  and setpoints stop and LAND is sent every 0.5 s (until disarm for a breach).
* **Offboard start** (real drone, `M2M_MODE` 1/2): after the pilot arms, requests offboard
  while `mission/ready` is true, the "offboard allowed" switch (`aux1`, `RC_MAP_AUX1`) is
  on, setpoints are fresh and nothing is latched; once in offboard it stops asking.
  `RC_MAP_OFFB_SW` must be 0.

Reads PX4's `fmu/out/vehicle_status_v1` (PX4 1.16 versioned topic) and
`fmu/out/vehicle_land_detected`. Log lines start with `[SAFETY]`.
