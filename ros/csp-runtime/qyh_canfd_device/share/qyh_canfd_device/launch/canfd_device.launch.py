"""
ZLG USBCANFD-200U 设备代理节点启动文件
管理两个 CAN 通道 (CAN1/CAN2), 各控制节点通过 topic 收发 CAN 帧
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_dir = get_package_share_directory('qyh_canfd_device')
    config_file = os.path.join(pkg_dir, 'config', 'canfd_device_params.yaml')

    canfd_device_node = Node(
        package='qyh_canfd_device',
        executable='canfd_device_node',
        name='canfd_device_node',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        canfd_device_node,
    ])
