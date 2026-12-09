import os

from launch import LaunchDescription
from launch.actions import GroupAction, TimerAction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node, PushRosNamespace
from ament_index_python.packages import get_package_share_directory
from launch.actions import SetEnvironmentVariable


# Mocap in sim (M2M_MODE=3): Gazebo flown as in the mocap lab.
#   - the landingplat plugin stops driving the pad and publishes fake OptiTrack
#     poses of every model on /mocap/<model>/pose (Gazebo must ALSO run with M2M_MODE=3:
#     export it in the terminal that starts `make px4_sitl gazebo-classic_...`)
#   - mocap_px4_bridge (lab package) feeds PX4 external vision, mocap_pad_bridge the
#     pad sea-state topics (time_synchro_gps_sys is not started in sim)
#   - do NOT play the boat bag: the pad's nav_filter/IMU come from mocap_pad_bridge
#   - PX4 must fuse vision instead of GPS: see load_nodes/px4/mocap_ekf2.params
def generate_launch_description():

    # ---------- Paths (portable) ----------
    apriltag_pkg = get_package_share_directory('apriltag2_node')
    rescue_pkg = get_package_share_directory('apriltag2_rescue_node')

    parameters_file_path = os.path.join(
        apriltag_pkg,
         'cfg', 'apriltag_sim.yaml'   # per-mode: camera, mounting, pad layout
    )

    parameters_file_path2 = os.path.join(
        rescue_pkg,
         'cfg', 'tag.yaml'
    )

    # ---------- Included launch ----------
    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('load_nodes'),
                'launch',
                'bridge.launch.py'
            )
        )
    )

    # ---------- Nodes ----------
    px4_bridge_node = Node(
        package='px4_bridge',
        executable='bridge_node',
        output='screen'
    )

    ultrasonic_node = Node(
        package='ultrasonic_sensor',
        executable='ultrasonic_sensor_node_Mocap2mav',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('ultrasonic_sensor'), 'config', 'ultrasonic_sim.yaml')]
    	# ,prefix='xterm -e gdb -ex run --args'
    )

    payload_node = Node(
        package='payload_releaser',
        executable='payload_releaser',
        output='screen'
    )

    safety_node = Node(
        package='guidance_system',
        executable='safety_handler_node',
        output='screen'
    )

    exec_node = Node(
        package='guidance_system',
        executable='executioner_node',
        output='screen',
        parameters=[{'mission_list': 'list_mocap.txt'}],
    )

    autom_node = Node(
        package='guidance_system',
        executable='autom_node',
        output='screen',
        # +90 deg: the camera is turned 90 deg from the nose (rescue/SEARCH heading only).
        parameters=[{'rescue_camera_heading_offset_rad': 1.57}],
    )

    apriltag_node = Node(
    package='apriltag2_node',
    executable='apriltag2_node',
    output='screen',
    parameters=[parameters_file_path]
    # ,prefix='xterm -e gdb -ex run --args'
)

    rescue_node = Node(
        package='apriltag2_rescue_node',
        executable='apriltag2_rescue_node',
        output='screen',
        parameters=[parameters_file_path2]
    	# ,prefix='xterm -e gdb -ex run --args'
    )

    # Both nodes default to sample_rate=30.0/fft_window_size=1024, tuned for
    # the old simulated plugin IMU's much faster publish rate. Their real
    # sources (/ulisse/nav_filter/data, /adnav_node/imu_raw) publish at
    # ~10 Hz — left at the 30 Hz default, the FFT identifier's bin->frequency
    # mapping comes out ~3x wrong (bad estimates) and the 1024-sample warm-up
    # window takes ~100+ s instead of the ~34 s the default was tuned for
    # (heaveValid stays false until then, blocking COMP/LAND). fft_window_size
    # dropped to 256 to keep warm-up time roughly in line with the original
    # 30 Hz/1024 tuning at the new 10 Hz rate.
    # peak_threshold raised from the 0.05 default to 0.2: against real
    # roll/pitch data, identify() was consistently hitting the 6-mode cap —
    # per-mode logs showed 2 genuinely dominant modes per axis (well above
    # 40% of the strongest mode's amplitude, and cross-validated against
    # each other — e.g. roll and yaw both independently identifying the
    # same 5.1s-period mode) plus a cluster of noise-floor peaks at
    # 6-16% of the max, which 0.05 let straight through as "modes",
    # feeding the Kalman observer several spurious frequencies and
    # producing a noisy, wrong-amplitude spa/estimate.
    spa_node = Node(
        package='spa_predictor',
        executable='spa_predictor_node',
        output='screen',
        parameters=[{'sample_rate': 10.0, 'fft_window_size': 256, 'peak_threshold': 0.2}],
    )

    heave_node = Node(
        package='heave_estimator',
        executable='heave_estimator_node',
        output='screen',
        parameters=[{'sample_rate': 10.0, 'fft_window_size': 128}],
    )

    # Same chain as the lab: the landingplat plugin plays mocap_optitrack and
    # publishes every Gazebo model on /mocap/<model>/pose; pick the drone and
    # the pad here (in the lab, mocap_optitrack's config gives /drone/pose and
    # /pad/pose).
    mocap_px4_bridge_node = Node(
        package='mocap_px4_bridge',
        executable='mocap_px4_bridge',
        name='mocap_px4_bridge',
        output='screen',
        parameters=[{'mocap_topic': '/splash/mocap/iris/pose',
                     'px4_topic': '/splash/fmu/in/vehicle_visual_odometry',
                     'drone_center_z_ned_m': 0.0}],   # sim: model origin is the centre
    )

    mocap_pad_bridge_node = Node(
        package='mocap_pad_bridge',
        executable='mocap_pad_bridge_node',
        output='screen',
        parameters=[
            os.path.join(get_package_share_directory('mocap_pad_bridge'), 'config', 'mocap_pad_bridge.yaml'),
            {'pad_pose_topic': '/splash/mocap/Landing_Site/pose'},
        ],
    )

    # Lab node, unchanged (same as in the lab launch): sets PX4's global origin
    # (lab lat/lon) and the computer's clock from PX4's GPS time (needs root;
    # as a normal user it just logs that it could not). Agent 'x500_1' gives
    # target_system 1; the remaps point it at our un-namespaced PX4 topics.
    gps_sync_node = Node(
        package='time_synchro_gps_sys', executable='time_synchro_gps_sys_main', output='screen',
        arguments=['splash'],   # agent name = our namespace: its topics are /splash/fmu/... directly
    )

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
    return LaunchDescription([GroupAction([PushRosNamespace('splash'),
        SetEnvironmentVariable(
			name='M2M_MODE',
			value='3'
		),
        bridge_launch,
        px4_bridge_node,
        ultrasonic_node,
        # payload_node,   # disabled: not used in our experiments (CPU on the Pi)
        apriltag_node,
        # rescue_node,   # disabled: not used in our experiments (CPU on the Pi)
        safety_node,
        # Started 10 s after the other nodes: it publishes each task once, so the guidance
        # (autom_node) and px4_bridge must already be listening. The timer fires after the
        # group's namespace scope has ended, so /splash is pushed again inside it.
        TimerAction(period=10.0, actions=[GroupAction([PushRosNamespace('/splash'), exec_node])]),
        autom_node,
        spa_node,
        heave_node,
        mocap_px4_bridge_node,
        mocap_pad_bridge_node,
        # gps_sync_node,   # not needed in sim: no real clock or GPS to sync
        boundaries_node,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(   # bag recording (record:=false to skip)
            os.path.join(get_package_share_directory('load_nodes'), 'launch', 'recording.launch.py'))),
    ])])
