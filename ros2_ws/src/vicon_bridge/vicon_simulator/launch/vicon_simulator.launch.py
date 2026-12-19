from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    topic = LaunchConfiguration('vicon_topic')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='default'),
        DeclareLaunchArgument('model', default_value='px4vision_0'),
        DeclareLaunchArgument('rate_hz', default_value='50.0'),
        DeclareLaunchArgument('vicon_topic', default_value='/vicon/vision01/vision01'),
        DeclareLaunchArgument('ev_topic', default_value='/fmu/in/vehicle_visual_odometry'),
        Node(
            package='vicon_simulator', executable='vicon_simulator',
            remappings=[('vicon_pose', topic)],
            parameters=[{
                'world': LaunchConfiguration('world'),
                'model': LaunchConfiguration('model'),
                'rate_hz': ParameterValue(LaunchConfiguration('rate_hz'), value_type=float),
            }],
        ),
        Node(
            package='vicon_px4_bridge', executable='vicon_to_px4_ev',
            parameters=[{
                'vicon_topic': topic,
                'ev_topic': LaunchConfiguration('ev_topic'),
                'use_header_stamp': True,
            }],
        ),
    ])
