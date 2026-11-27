"""Compatibility entry for the fixed, native motor runtime.

The hardware process creates CAN, posture and optional head in order. It exposes
read-only inventory but no component load/unload service. All cyclic transport
uses local admission, completion and feedback channels.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


_MOTOR_SCHEDULE_ARGUMENTS = {
    'motor_schedule_profile': ('QYH_MOTOR_SCHEDULE_PROFILE', 'baseline'),
    'csp_cpu': ('QYH_CSP_CPU', '-1'),
    'csp_fifo_priority': ('QYH_CSP_FIFO_PRIORITY', '0'),
    'can_tx_cpu': ('QYH_CAN_TX_CPU', '-1'),
    'can_rx_cpu': ('QYH_CAN_RX_CPU', '-1'),
}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable_canfd_device', default_value='true'),
        DeclareLaunchArgument('enable_head', default_value='true'),
        # Retain upper-level G3 daemon arguments; these old axes are obsolete.
        DeclareLaunchArgument('enable_lift', default_value='true'),
        DeclareLaunchArgument('enable_waist', default_value='true'),
        *(DeclareLaunchArgument(name, default_value=EnvironmentVariable(env, default_value=default))
          for name, (env, default) in _MOTOR_SCHEDULE_ARGUMENTS.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('qyh_motor_runtime'), 'launch', 'motor_runtime.launch.py',
            ])),
            launch_arguments={
                name: LaunchConfiguration(name) for name in ('enable_head', *_MOTOR_SCHEDULE_ARGUMENTS)
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_canfd_device')),
        ),
    ])
