import os

from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory


# Mocap lab (M2M_MODE=1): the real drone (Raspberry Pi + Pixracer) flown on
# OptiTrack.
#   OptiTrack/Motive --NatNet--> mocap_optitrack --> /drone/pose, /pad/pose
#        /drone/pose --> mocap_px4_bridge --> PX4 external vision
#        /pad/pose   --> mocap_pad_bridge --> pad nav_filter/data + IMU
#   time_synchro_gps_sys --> PX4 global origin (+ clock from GPS when there is a fix)
#   Pi camera (v4l2_camera) --> apriltag2_node --> guidance
#   MicroXRCEAgent <--serial--> PX4 (uXRCE-DDS)
#
# Build with M2M_MODE=1 exported (real ultrasonic / payload code).
# PX4 must fuse vision instead of GPS: see load_nodes/px4/mocap_ekf2.params.
# In Motive: Up Axis = Z (mocap_px4_bridge's axis conversion assumes it),
# NatNet streaming (multicast) on, and the drone/pad Streaming IDs matching
# mocap_optitrack/config/mocap.yaml.
#
# Example:
#   ros2 launch load_nodes ros2_mocap.launch.py
# Pieces that run elsewhere or are not installed can be switched off:
#   start_optitrack:=false start_camera:=false start_agent:=false
def generate_launch_description():

    args = [
        DeclareLaunchArgument('mission_list', default_value='list_mocap.txt',
                              description='Mission file in common/lists (e.g. list_mocap_home.txt: '
                                          'take off, go to the point, land back at the take-off point)'),
        DeclareLaunchArgument('start_optitrack', default_value='true',
                              description='Start mocap_optitrack (OptiTrack NatNet client) here'),
        DeclareLaunchArgument('mocap_after_gps_sync_s', default_value='2.0',
                              description='mocap_optitrack starts this many seconds after '
                                          'time_synchro_gps_sys has set the clock and exited, so its '
                                          'Motive-to-Pi time offset is learned on the final clock'),
        DeclareLaunchArgument('start_camera', default_value='true',
                              description='Start the Pi camera driver (v4l2_camera)'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0',
                              description='Camera device (legacy Pi camera stack)'),
        DeclareLaunchArgument('start_agent', default_value='true',
                              description='Start MicroXRCEAgent (PX4 <-> ROS 2 link)'),
        DeclareLaunchArgument('agent_device', default_value='/dev/ttyAMA0',
                              description='Serial port wired to the flight controller'),
        DeclareLaunchArgument('agent_baud', default_value='2000000',
                              description='Must match the PX4 serial port baud (e.g. SER_TEL2_BAUD)'),
    ]

    # ---------- Parameter files ----------
    apriltag_params = os.path.join(get_package_share_directory('apriltag2_node'),
                                   'cfg', 'apriltag_mocap.yaml')
    rescue_params = os.path.join(get_package_share_directory('apriltag2_rescue_node'),
                                 'cfg', 'tag_real.yaml')
    optitrack_params = os.path.join(get_package_share_directory('mocap_optitrack'),
                                    'config', 'mocap.yaml')
    mocap_px4_bridge_params = os.path.join(get_package_share_directory('mocap_px4_bridge'),
                                           'config', 'params.yaml')
    mocap_pad_bridge_params = os.path.join(get_package_share_directory('mocap_pad_bridge'),
                                           'config', 'mocap_pad_bridge.yaml')

    # ---------- External pieces (optional) ----------
    # OptiTrack client (lab package): one PoseStamped per rigid body listed in
    # mocap_optitrack/config/mocap.yaml (drone -> /drone/pose, pad -> /pad/pose).
    optitrack = Node(
        package='mocap_optitrack',
        executable='mocap_node',
        name='mocap_node',
        output='screen',
        prefix='nice -n -5',   # mocap -> PX4 path first (needs the nice limit: mocap_environment.sh)
        parameters=[optitrack_params],
        condition=IfCondition(LaunchConfiguration('start_optitrack')),
    )

    # Pi camera v2 on the legacy camera stack (/dev/video0). The compressed
    # transport publishes /apriltag/image/compressed/compressed with format
    # "rgb8; jpeg compressed bgr8", which is what apriltag2_node decodes.
    camera = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        output='screen',
        parameters=[{'video_device': LaunchConfiguration('video_device'),
                     'image_size': [640, 480],
                     'time_per_frame': [1, 15],   # 15 fps: AprilTag can't use more on the Pi 3; fewer frames to move and compress
                     'output_encoding': 'rgb8'}],
        remappings=[('image_raw', '/splash/apriltag/image/compressed'),
                    ('camera_info', '/splash/apriltag/image/camera_info')],
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    # Compress the camera image for apriltag2_node, which subscribes to
    # /apriltag/image/compressed/compressed. v4l2_camera's own compressed output
    # doesn't show up on the Pi, so republish it explicitly.
    camera_compress = Node(
        package='image_transport',
        executable='republish',
        arguments=['raw', 'compressed'],
        output='screen',
        remappings=[('in', '/splash/apriltag/image/compressed'),
                    ('out/compressed', '/splash/apriltag/image/compressed/compressed')],
        condition=IfCondition(LaunchConfiguration('start_camera')),
    )

    # PX4 <-> ROS 2 link (uXRCE-DDS client on the Pixracer, agent here).
    agent = ExecuteProcess(
        # nice -5: the PX4 link goes first (needs the nice limit set by mocap_environment.sh).
        cmd=['nice', '-n', '-5', 'MicroXRCEAgent', 'serial', '--dev', LaunchConfiguration('agent_device'),
             '-b', LaunchConfiguration('agent_baud')],
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_agent')),
    )

    # ---------- Our nodes ----------
    px4_bridge_node = Node(package='px4_bridge', executable='bridge_node', output='screen')

    ultrasonic_node = Node(package='ultrasonic_sensor',
                           executable='ultrasonic_sensor_node_Mocap2mav', output='screen',
                           parameters=[os.path.join(get_package_share_directory('ultrasonic_sensor'), 'config', 'ultrasonic.yaml')])

    payload_node = Node(package='payload_releaser', executable='payload_releaser', output='screen')

    safety_node = Node(package='guidance_system', executable='safety_handler_node', output='screen')

    # ready_pad_pose_topic: pad rigid body for the /mission/ready check (mission has a LAND task).
    exec_node = Node(package='guidance_system', executable='executioner_node', output='screen',
                     parameters=[{'mission_list': LaunchConfiguration('mission_list'),
                                  'ready_pad_pose_topic': '/splash/pad/pose'}])

    autom_node = Node(package='guidance_system', executable='autom_node', output='screen',
                      # +90 deg: the camera is turned 90 deg from the nose (rescue/SEARCH heading only).
                      parameters=[{'rescue_camera_heading_offset_rad': 1.57}])

    apriltag_node = Node(package='apriltag2_node', executable='apriltag2_node', output='screen',
                         parameters=[apriltag_params])

    rescue_node = Node(package='apriltag2_rescue_node', executable='apriltag2_rescue_node',
                       output='screen', parameters=[rescue_params])

    # Same estimator settings as the sim launch files (10 Hz input).
    # SPA and heave run at lower CPU priority (nice 10): on the Pi 3 their bursts delayed
    # the mocap -> PX4 vision stream (>0.1 s) and the readiness check dropped briefly.
    spa_node = Node(package='spa_predictor', executable='spa_predictor_node', output='screen',
                    prefix='nice -n 10',   # lower CPU priority: the mocap -> PX4 path goes first
                    parameters=[{'sample_rate': 10.0, 'fft_window_size': 256, 'peak_threshold': 0.2}])

    heave_node = Node(package='heave_estimator', executable='heave_estimator_node', output='screen',
                    prefix='nice -n 10',   # lower CPU priority: the mocap -> PX4 path goes first
                      parameters=[{'sample_rate': 10.0, 'fft_window_size': 128}])

    # Drone pose -> PX4 external vision (lab package, config/params.yaml).
    mocap_px4_bridge_node = Node(package='mocap_px4_bridge', executable='mocap_px4_bridge',
                                 name='mocap_px4_bridge', output='screen',
                                 prefix='nice -n -5',   # mocap -> PX4 path first
                                 parameters=[mocap_px4_bridge_params])

    # Pad pose -> catamaran-style sea-state topics for the guidance.
    mocap_pad_bridge_node = Node(package='mocap_pad_bridge', executable='mocap_pad_bridge_node',
                                 output='screen', parameters=[mocap_pad_bridge_params])

    # Lab node, unchanged: sets PX4's global origin (lab lat/lon) and, once PX4's
    # GPS reports UTC time, the computer's clock (needs root; indoors there is
    # no fix, so that part simply never happens). It is written for the lab's
    # namespaced drones (/x500_N/fmu/...): agent 'x500_1' gives target_system 1,
    # and the remaps point it at our un-namespaced PX4 topics.
    gps_sync_node = Node(
        package='time_synchro_gps_sys', executable='time_synchro_gps_sys_main', output='screen',
        arguments=['splash'],   # agent name = our namespace: its topics are /splash/fmu/... directly
    )

    # mocap_optitrack learns the Motive-to-Pi clock offset from its first samples and
    # never lets it grow, so if the GPS sync moves the Pi clock forward afterwards, every
    # pose stamp lags by the jump and PX4 drops all vision. So start it only once the
    # GPS sync has finished (clock set, global origin acked), plus a small margin.
    # Note: no GPS fix -> the sync never finishes -> mocap never starts.
    optitrack_after_sync = RegisterEventHandler(OnProcessExit(
        target_action=gps_sync_node,
        on_exit=[TimerAction(period=LaunchConfiguration('mocap_after_gps_sync_s'),
                             actions=[optitrack])]))

    # Lab boundary check (mocap_boundaries_check): on a breach (drone within 5 cm of a
    # wall/ceiling, outside the lab polygon, or no position while armed) it sends PX4 LAND
    # and flags out_of_mocap on /mocap_boundaries/input_setpoint, which px4_bridge also
    # acts on. Boundaries in mocap_boundaries_check/config/mocap_boundaries.yaml.
    # Written for namespaced PX4 topics (x500_1); remapped to ours.
    boundaries_node = Node(
        package='mocap_boundaries_check', executable='mocap_boundaries_check_main', output='screen',
        arguments=['x500_1'],
        parameters=[os.path.join(get_package_share_directory('mocap_boundaries_check'),
                                 'config', 'mocap_boundaries.yaml')],
        remappings=[('/x500_1/fmu/out/vehicle_odometry', '/splash/fmu/out/vehicle_odometry'),
                    ('/x500_1/fmu/out/vehicle_status', '/splash/fmu/out/vehicle_status_v1'),  # PX4 1.16 versioned topic
                    ('/x500_1/fmu/in/vehicle_command', '/splash/fmu/in/vehicle_command'),
                    ('/x500_1/input_setpoint', '/splash/mocap_boundaries/input_setpoint'),
                    # The lab node also listens to the other drones of its 3-drone ring
                    # (x500_2, x500_3) and lands ours if one of them breaches. Other teams'
                    # drones in the lab may use those names, so point them at unused topics.
                    ('/x500_2/input_setpoint', '/splash/mocap_boundaries/unused_x500_2'),
                    ('/x500_3/input_setpoint', '/splash/mocap_boundaries/unused_x500_3')],
    )

        # Every node runs in the 'splash' namespace (avoids clashes with other drones in the lab);
    # PX4's DDS topics are under /splash too (PX4_UXRCE_DDS_NS / extras.txt).
    return LaunchDescription(args + [GroupAction([PushRosNamespace('splash'),
        SetEnvironmentVariable(name='M2M_MODE', value='1'),
        agent,
        optitrack_after_sync,   # mocap_optitrack, started after gps_sync_node exits
        camera,
        camera_compress,
        px4_bridge_node,
        ultrasonic_node,
        # payload_node,   # disabled: not used in our experiments (CPU on the Pi)
        apriltag_node,
        # rescue_node,   # disabled: not used in our experiments (CPU on the Pi)
        safety_node,
        exec_node,
        autom_node,
        spa_node,
        heave_node,
        mocap_px4_bridge_node,
        mocap_pad_bridge_node,
        gps_sync_node,
        boundaries_node,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(   # bag recording (record:=false to skip)
            os.path.join(get_package_share_directory('load_nodes'), 'launch', 'recording.launch.py'))),
    ])])
