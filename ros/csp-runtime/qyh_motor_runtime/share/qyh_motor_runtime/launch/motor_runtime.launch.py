from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_SCHEDULING = {
    'csp_cpu': ('QYH_CSP_CPU', '-1', 'CSP worker CPU, -1 leaves it unpinned'),
    'csp_fifo_priority': ('QYH_CSP_FIFO_PRIORITY', '0', 'CSP FIFO priority, 0 keeps SCHED_OTHER'),
    'can_tx_cpu': ('QYH_CAN_TX_CPU', '-1', 'CAN TX worker CPU, -1 leaves it unpinned'),
    'can_rx_cpu': ('QYH_CAN_RX_CPU', '-1', 'CAN RX worker CPU, -1 leaves it unpinned'),
}


def _launch_runtime(context):
    profile = LaunchConfiguration('motor_schedule_profile').perform(context)
    scheduling = {}
    for name in _SCHEDULING:
        value = LaunchConfiguration(name).perform(context)
        try:
            scheduling[name] = int(value)
        except ValueError as error:
            raise ValueError(f'{name} must be an integer, got {value!r}') from error

    reserved_cpu = ''
    reservation_scope = 'worker placement only'
    if profile == 'reserved_csp':
        csp, tx, rx = (scheduling[name] for name in ('csp_cpu', 'can_tx_cpu', 'can_rx_cpu'))
        if min(csp, tx, rx) < 0 or csp in (tx, rx):
            raise ValueError(
                'reserved_csp requires explicit csp_cpu/can_tx_cpu/can_rx_cpu, '
                'with CAN TX and RX on CPUs other than the CSP CPU'
            )
        reserved_cpu = str(csp)
        reservation_scope = 'motor-runtime threads only; other processes and IRQs are external'

    requested = ', '.join(f'{name}={value}' for name, value in scheduling.items())
    return [
        LogInfo(msg=f'Motor scheduling request {profile}: {requested} ({reservation_scope})'),
        Node(
            package='qyh_motor_runtime', executable='motor_runtime',
            name='qyh_motor_runtime', output='screen',
            additional_env={'QYH_RUNTIME_RESERVED_CSP_CPU': reserved_cpu},
            parameters=[{
                'enable_head': ParameterValue(LaunchConfiguration('enable_head'), value_type=bool),
                **scheduling,
            }],
        ),
    ]


def generate_launch_description():
    # Per-worker qualification settings, independent of motion parameters.
    return LaunchDescription([
        DeclareLaunchArgument('enable_head', default_value='true'),
        DeclareLaunchArgument(
            'motor_schedule_profile',
            default_value=EnvironmentVariable('QYH_MOTOR_SCHEDULE_PROFILE', default_value='baseline'),
            choices=['baseline', 'reserved_csp'],
            description='CSP reservation inside motor runtime; host-wide CPU isolation is separate',
        ),
        *(DeclareLaunchArgument(name, default_value=EnvironmentVariable(env, default_value=default),
                                description=description)
          for name, (env, default, description) in _SCHEDULING.items()),
        OpaqueFunction(function=_launch_runtime),
    ])
