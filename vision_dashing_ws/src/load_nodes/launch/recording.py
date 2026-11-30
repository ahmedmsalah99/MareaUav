"""Bag recording for the experiment launch files (sim, sim_mocap, mocap, real).

Used by ros2_*.launch.py:

    from recording import recording_args, recording_action
    args = recording_args('mocap')               # default bag name prefix
    ... LaunchDescription(args + [..., recording_action('mocap')])

Launch arguments it adds:
    record:=true|false   record a bag (default true)
    bag_prefix:=<name>   bag folder name prefix (default: the mode, e.g. 'mocap')
    bag_dir:=<path>      where bags go (default ~/marea_bags)

Bag folder: <bag_dir>/<bag_prefix>_<YYYY-MM-DD_HH-MM-SS>, zstd-compressed.
No camera images are recorded (they would fill the Pi); everything else the
analysis needs is: drone/pad poses (incl. mocap ground truth), setpoints,
landing state/diagnostics, vision estimates, sonar, heave/SPA, PX4 status.
"""

import datetime
import os

from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

NS = '/splash'

# Topics recorded in every mode (relative to NS).
_COMMON = [
    # PX4
    'fmu/out/vehicle_odometry', 'fmu/out/vehicle_status_v1', 'fmu/out/vehicle_local_position',
    'fmu/out/vehicle_attitude', 'fmu/out/estimator_status_flags', 'fmu/out/vehicle_land_detected',
    'fmu/out/manual_control_setpoint', 'fmu/out/battery_status', 'fmu/out/sensor_combined',
    'fmu/in/trajectory_setpoint', 'fmu/in/offboard_control_mode', 'fmu/in/vehicle_command',
    # Guidance / mission
    'vision_position_estimate', 'local_position_sp', 'actual_task', 'landing/diagnostics',
    'mission/ready', 'drone_state', 'safety', 'safety_ack', 'mocap_boundaries/input_setpoint',
    # Pad estimate (vision) and pad truth where available
    'platform_center', 'platform_center_gt', 'rescue', 'platRob', 'nav_pose', 'Landing_Site/pose',
    # Sonar
    'ultrasonic/sonar', 'UltrasonicSensor/platform',
    # Sea state
    'heave/position', 'heave/velocity', 'heave/prediction_position', 'heave/prediction_velocity',
    'heave/prediction_position_comp', 'heave/prediction_velocity_comp',
    'spa/estimate', 'spa/prediction', 'spa/prediction_horizon',
]

# Boat topics are global (the real boat publishes them).
_GLOBAL = ['/ulisse/nav_filter/data', '/adnav_node/imu_raw']

_PER_MODE = {
    'sim':       [],
    'sim_mocap': ['mocap/iris/pose', 'mocap/Landing_Site/pose', 'fmu/in/vehicle_visual_odometry'],
    'mocap':     ['drone/pose', 'pad/pose', 'fmu/in/vehicle_visual_odometry'],
    'sea':       ['fmu/out/vehicle_gps_position'],
}


def recording_args(default_prefix):
    return [
        DeclareLaunchArgument('record', default_value='true',
                              description='Record a bag of this run (true/false)'),
        DeclareLaunchArgument('bag_prefix', default_value=default_prefix,
                              description='Bag folder name prefix (date and time are appended)'),
        DeclareLaunchArgument('bag_dir', default_value='~/marea_bags',
                              description='Folder the bags are written to'),
    ]


def _start(context, mode):
    prefix = LaunchConfiguration('bag_prefix').perform(context)
    bag_dir = os.path.expanduser(LaunchConfiguration('bag_dir').perform(context))
    os.makedirs(bag_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    out = os.path.join(bag_dir, f'{prefix}_{stamp}')
    topics = [f'{NS}/{t}' for t in _COMMON + _PER_MODE[mode]] + _GLOBAL
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', out,
             '--compression-mode', 'file', '--compression-format', 'zstd'] + topics,
        output='screen')]


def recording_action(mode):
    """mode: 'sim', 'sim_mocap', 'mocap' or 'sea'."""
    if mode not in _PER_MODE:
        raise ValueError(f'unknown recording mode {mode!r}')
    return OpaqueFunction(function=_start, kwargs={'mode': mode},
                          condition=IfCondition(LaunchConfiguration('record')))
