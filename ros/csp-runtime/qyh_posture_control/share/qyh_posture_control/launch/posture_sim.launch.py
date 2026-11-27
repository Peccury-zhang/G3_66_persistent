"""Run only the posture controller and a simulated CAN endpoint."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulation_domain', default_value='179'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('simulation_domain')),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        Node(package='qyh_posture_control', executable='posture_fake_can.py', output='screen'),
        Node(package='qyh_posture_control', executable='posture_control_node', output='screen',
             parameters=[{'transport_mode': 'ros_sim'}]),
    ])
