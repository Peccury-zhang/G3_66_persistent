from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('qyh_posture_control'),
        'config',
        'posture_params.yaml',
    ])

    return LaunchDescription([
        Node(
            package='qyh_posture_control',
            executable='posture_control_node',
            name='posture_control_node',
            output='screen',
            parameters=[params],
        ),
    ])
