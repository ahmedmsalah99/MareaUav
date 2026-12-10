import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    # Note: radiation_type ULTRASOUND=0 INFRARED=1
    # See https://github.com/ros-tooling/topic_tools/blob/jazzy/topic_tools/topic_tools/relay_field.py

    # sonar_F_L_node = Node(
    #             package='topic_tools',
    #             executable='relay_field',
    #             name='sonar_relay',
    #             output='screen',
    #             respawn=True,
    #             respawn_delay=2.0,
    #             arguments=['/splash/laser/sonar', '/splash/ultrasonic/sonar', 'sensor_msgs/msg/Range', \
    #                         '{ \
    #                             header: { \
    #                                     stamp: {sec: m.header.stamp.sec, nanosec: m.header.stamp.nanosec}, \
    #                                     frame_id: m.header.frame_id \
    #                                   }, \
    #                             field_of_view: 0.1, \
    #                             max_range: m.range_max, \
    #                             min_range: m.range_min, \
    #                             radiation_type: 0, \
    #                             range: "min(m.ranges)", \
    #                           } \
    #                      ']
    #         )
    sonar_F_L_node = Node(
    package='topic_tools',
    executable='relay_field',
    name='sonar_relay',
    output='screen',
    respawn=True,
    respawn_delay=2.0,
    arguments=[
        '/splash/laser/sonar', 
        '/splash/ultrasonic/sonar', 
        'sensor_msgs/msg/Range',
        # Centre ray of the cone (index len//2 of the 5x5 scan), like a single-beam sonar
        # pointing straight down. The minimum of the cone read the raised edge of a tilted
        # pad, i.e. 2-8 cm short in the unscaled sea. No echo (inf) -> range_max.
        '{header: m.header, \
          field_of_view: 0.1, \
          max_range: m.range_max, \
          min_range: m.range_min, \
          radiation_type: 0, \
          range: "m.range_max if m.ranges[len(m.ranges)//2] > m.range_max else m.ranges[len(m.ranges)//2]"}'
    ]
)
     # Create the launch description and populate
    ld = LaunchDescription()

    # Add the actions to launch all of the navigation nodes
    ld.add_action(sonar_F_L_node)

    return ld