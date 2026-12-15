"""Bag recording, included by the experiment launch files (sim, sim_mocap, mocap, real).

Included (inside their 'splash' group, after they set M2M_MODE):

    IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('load_nodes'), 'launch', 'recording.launch.py')))

The mode comes from M2M_MODE (0 sim, 1 mocap, 2 sea, 3 mocap sim): it picks the
mode-specific topics (mocap ground truth, GPS) and the default bag name prefix.

Launch arguments (also settable on the parent launch's command line):
    record:=true|false   record a bag (default true)
    bag_prefix:=<name>   bag folder name prefix (default: the mode, e.g. 'mocap')
    bag_dir:=<path>      where bags go (default ~/marea_bags)

Bag folder: <bag_dir>/<bag_prefix>_<YYYY-MM-DD_HH-MM-SS>. Not compressed while recording
(compressing the last file at Ctrl+C took longer than launch allows, so the
recorder was killed before writing metadata.yaml); compress afterwards if needed.
No camera images are recorded (they would fill the Pi); everything else the
analysis needs is: drone/pad poses (incl. mocap ground truth), setpoints,
landing state/diagnostics, vision estimates, sonar, heave/SPA, PX4 status.
"""

import datetime
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration

NS = '/splash'

# Topics recorded in every mode (relative to NS).
_COMMON = [
    # PX4
    'fmu/out/vehicle_odometry', 'fmu/out/vehicle_status_v1',
    'fmu/out/estimator_status_flags', 'fmu/out/vehicle_land_detected',
    'fmu/out/battery_status',
    'fmu/in/trajectory_setpoint', 'fmu/in/vehicle_command',
    # Guidance / mission
    'vision_position_estimate', 'local_position_sp', 'actual_task', 'landing/diagnostics',
    'mission/ready', 'drone_state', 'safety', 'safety_ack', 'mocap_boundaries/input_setpoint',
    # Pad estimate (vision) and pad truth where available
    'platform_center', 'platform_center_gt', 'platform_center/n_tags', 'platRob', 'Landing_Site/pose',
    # Sonar
    'UltrasonicSensor/platform', 'UltrasonicSensor/raw',
    # Sea state
    'heave/position', 'heave/velocity', 'heave/prediction_position', 'heave/prediction_velocity',
    'heave/prediction_position_comp', 'heave/prediction_velocity_comp',
    'spa/estimate', 'spa/prediction', 'spa/prediction_horizon',
]

# Boat topics are global (the real boat publishes them).
# Not recorded (not used by scripts/analysis, heavy or duplicated): fmu/out/sensor_combined,
# fmu/out/manual_control_setpoint, fmu/in/offboard_control_mode (20 Hz heartbeat), rescue
# (node disabled), nav_pose (= vehicle_odometry), ultrasonic/sonar (raw/platform kept),
# /adnav_node/imu_raw (50 Hz pad IMU, used live by the guidance only).
_GLOBAL = ['/ulisse/nav_filter/data']

# M2M_MODE -> mode name (default bag prefix) and its extra topics.
_MODE_NAMES = {'0': 'sim', '1': 'mocap', '2': 'sea', '3': 'sim_mocap'}
_PER_MODE = {
    'sim':       ['mocap/iris/pose', 'mocap/Landing_Site/pose'],   # Gazebo truth (landingplat plugin)
    'sim_mocap': ['mocap/iris/pose', 'mocap/Landing_Site/pose', 'fmu/in/vehicle_visual_odometry'],
    'mocap':     ['drone/pose', 'pad/pose', 'fmu/in/vehicle_visual_odometry'],
    'sea':       ['fmu/out/vehicle_gps_position'],
}


def _start(context):
    m2m = EnvironmentVariable('M2M_MODE', default_value='').perform(context)
    if m2m not in _MODE_NAMES:
        raise RuntimeError(f"recording.launch.py: M2M_MODE must be 0-3, got '{m2m}'")
    mode = _MODE_NAMES[m2m]
    prefix = LaunchConfiguration('bag_prefix').perform(context) or mode
    bag_dir = os.path.expanduser(LaunchConfiguration('bag_dir').perform(context))
    os.makedirs(bag_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    out = os.path.join(bag_dir, f'{prefix}_{stamp}')
    topics = [f'{NS}/{t}' for t in _COMMON + _PER_MODE[mode]] + _GLOBAL
    return [ExecuteProcess(
        # nice 10: recording yields the CPU to the flight-critical nodes (Pi 3).
        cmd=['nice', '-n', '10', 'ros2', 'bag', 'record', '-o', out] + topics,
        output='screen',
        # On Ctrl+C give the recorder time to flush and write metadata.yaml before
        # launch escalates to SIGTERM / SIGKILL (default ~5 s).
        sigterm_timeout='30', sigkill_timeout='30')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record', default_value='true',
                              description='Record a bag of this run (true/false)'),
        DeclareLaunchArgument('bag_prefix', default_value='',
                              description='Bag folder name prefix (default: the mode); date and time are appended'),
        DeclareLaunchArgument('bag_dir', default_value='~/marea_bags',
                              description='Folder the bags are written to'),
        OpaqueFunction(function=_start, condition=IfCondition(LaunchConfiguration('record'))),
    ])
