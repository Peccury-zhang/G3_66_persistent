#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


_MOTOR_SCHEDULE_ARGUMENTS = {
    'motor_schedule_profile': ('QYH_MOTOR_SCHEDULE_PROFILE', 'baseline'),
    'csp_cpu': ('QYH_CSP_CPU', '-1'),
    'csp_fifo_priority': ('QYH_CSP_FIFO_PRIORITY', '0'),
    'can_tx_cpu': ('QYH_CAN_TX_CPU', '-1'),
    'can_rx_cpu': ('QYH_CAN_RX_CPU', '-1'),
}


def generate_launch_description():
    # 声明launch参数
    declare_enable_tianji = DeclareLaunchArgument(
        'enable_tianji', default_value='true',
        description='启用天机机械臂控制'
    )
    
    declare_enable_chassis = DeclareLaunchArgument(
        'enable_chassis', default_value='true',
        description='启用底盘控制'
    )
    
    declare_enable_task_engine = DeclareLaunchArgument(
        'enable_task_engine', default_value='true',
        description='启用任务引擎'
    )
    
    declare_enable_lift = DeclareLaunchArgument(
        'enable_lift', default_value='true',
        description='启用升降台控制'
    )
    
    declare_enable_gripper = DeclareLaunchArgument(
        'enable_gripper', default_value='true',
        description='启用夹爪控制'
    )
    
    declare_enable_waist = DeclareLaunchArgument(
        'enable_waist', default_value='true',
        description='启用腰部控制'
    )
    
    declare_enable_canfd_device = DeclareLaunchArgument(
        'enable_canfd_device', default_value='true',
        description='启用CAN FD设备代理 (升降/腰部共用)'
    )

    # 注意: G3 没有 STM32 板卡 (电源开关机控制), 因此不启动 qyh_stm_bridge

    declare_enable_auto_align = DeclareLaunchArgument(
        'enable_auto_align', default_value='true',
        description='启用自动对齐'
    )
    
    declare_enable_gripper_vertical = DeclareLaunchArgument(
        'enable_gripper_vertical', default_value='true',
        description='启用夹爪垂直向下'
    )
    
    declare_enable_vr = DeclareLaunchArgument(
        'enable_vr', default_value='true',
        description='启用VR遥操作'
    )
    
    declare_enable_bag_recorder = DeclareLaunchArgument(
        'enable_bag_recorder', default_value='true',
        description='启用Bag录制'
    )
    
    declare_enable_head_camera = DeclareLaunchArgument(
        'enable_head_camera', default_value='true',
        description='启用摄像头（头部相机）'
    )

    declare_enable_left_camera = DeclareLaunchArgument(
        'enable_left_camera', default_value='true',
        description='启用左相机'
    )

    declare_enable_right_camera = DeclareLaunchArgument(
        'enable_right_camera', default_value='true',
        description='启用右相机'
    )

    declare_enable_vision_service = DeclareLaunchArgument(
        'enable_vision_service', default_value='true',
        description='启用视觉检测服务'
    )

    declare_enable_select_image = DeclareLaunchArgument(
        'enable_select_image', default_value='true',
        description='启用图像截取节点 (订阅三路相机, 提供 /select_image/save 服务)'
    )

    declare_enable_act_inference = DeclareLaunchArgument(
        'enable_act_inference', default_value='true',
        description='启用 ACT TensorRT 推理节点'
    )

    declare_enable_act_task_monitor = DeclareLaunchArgument(
        'enable_act_task_monitor', default_value='true',
        description='启用 ACT 推理任务结束条件监视器'
    )

    declare_enable_face_recognition = DeclareLaunchArgument(
        'enable_face_recognition', default_value='true',
        description='启用人脸识别节点（启动后待命，由服务控制启停）'
    )

    declare_enable_tts = DeclareLaunchArgument(
        'enable_tts', default_value='true',
        description='启用 TTS 语音桥接节点 (推理服务由 systemd qyh-tts-server 独立管理)'
    )

    declare_enable_light = DeclareLaunchArgument(
        'enable_light', default_value='true',
        description='启用灯带控制节点 (串口全彩灯带控制器, /light_control/set_color)'
    )

    declare_enable_pad_link = DeclareLaunchArgument(
        'enable_pad_link', default_value='true',
        description='启用 Pad 连接节点 (TCP server 端口 5000, /pad_link/send)'
    )
    
    # declare_enable_web_video = DeclareLaunchArgument(
    #     'enable_web_video', default_value='true',
    #     description='启用Web视频服务'
    # )
    
    # 获取环境变量
    qyh_data_path = EnvironmentVariable('QYH_ACTION_WORKSPACE', default_value=EnvironmentVariable(
        'QYH_MODEL_ACTIONS_DIR', default_value=EnvironmentVariable('QYH_DATA_PATH',
            default_value=os.path.expanduser('~/qyh-robot-system/model_actions'))))
    
    # 1. 天机机械臂控制节点
    tianji_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_tianji_control'),
                'launch',
                'tianji_control.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_tianji'))
    )
    
    # 2. 底盘控制节点
    chassis_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_linkhou_control'),
                'launch',
                'linkhou_control.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_chassis'))
    )
    
    # 3. 任务引擎节点
    task_engine_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_task_engine'),
                'launch',
                'task_engine.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_task_engine'))
    )
    
    # 4. CAN 电机组合容器 (canfd_device + 升降 + 腰部, 同进程零拷贝通信)
    can_motor_container_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('bringup'),
                'launch',
                'can_motor_container.launch.py'
            ])
        ]),
        launch_arguments={
            'enable_canfd_device': LaunchConfiguration('enable_canfd_device'),
            'enable_lift': LaunchConfiguration('enable_lift'),
            'enable_waist': LaunchConfiguration('enable_waist'),
            **{name: LaunchConfiguration(name) for name in _MOTOR_SCHEDULE_ARGUMENTS},
        }.items(),
    )
    
    # 5. 末端执行器控制节点: 据 config.bash 的 GLOBAL_HAND_TYPE 选择 普通夹爪 或 五指手。
    #    enable_gripper 仍是总开关(控制是否启动末端执行器子系统)。
    hand_type = os.environ.get('GLOBAL_HAND_TYPE', 'gripper').strip().lower()
    use_omnihand = hand_type in ('omnihand', 'o10', 'five_finger', '5finger', '五指手')

    gripper_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_gripper_control'),
                'launch',
                'gripper.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_gripper'))
    )

    # 五指手 (OmniHand 2025 O10) 启动 — 仅在 GLOBAL_HAND_TYPE=omnihand 时选用。
    omnihand_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_omnihand_control'),
                'launch',
                'omnihand.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_gripper'))
    )

    # 末端执行器二选一: 五指手 或 普通夹爪 (启动时打印所选类型便于排查)
    print(f"[daemon.launch] GLOBAL_HAND_TYPE={hand_type!r} -> "
          f"{'OmniHand 五指手' if use_omnihand else '普通夹爪'}")
    end_effector_launch = omnihand_control_launch if use_omnihand else gripper_control_launch

    # 五指手 CANFD 透传桥: 把 Marvin 末端 CANFD 通道映射成虚拟 SocketCAN (vcan0/vcan1),
    # 供 OmniHand SDK 的 create_hand_socketcan 使用。仅在选用五指手时启动。
    # 需先由 systemd (qyh-eef-vcan.service) 建好 vcan0/vcan1, 并启用 Tianji eef_canfd。
    eef_vcan_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_eef_vcan_bridge'),
                'launch',
                'eef_vcan_bridge.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_gripper'))
    )

    # 6. STM板卡串口桥接 (电源按钮/软件关机等) — G3 无 STM32 板卡, 已移除

    # 9. VR Bridge启动 (WebSocket模式)
    vr_input_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_vr_bridge'),
                'launch',
                'vr_teleop.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_vr'))
    )
    
    # 10. VR Teleop启动
    vr_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_dual_arm_teleop_python'),
                'launch',
                'qyh_dual_teleop_launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_vr'))
    )
    
    # 11. VR Button Event启动
    vr_button_event_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_vr_button_event'),
                'launch',
                'qyh_vr_button_event.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_vr'))
    )
    
    # 12. Bag录制节点
    bag_recorder_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_bag_recorder'),
                'launch',
                'bag_recorder.launch.py'
            ])
        ]),
        launch_arguments={
            'base_path': qyh_data_path
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_bag_recorder'))
    )
    
    # 13. 摄像头节点（左右相机开关透传给 qyh.launch.py）
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('orbbec_camera'),
                'launch',
                'qyh.launch.py'
            ])
        ]),
        launch_arguments={
            'enable_left_camera': LaunchConfiguration('enable_left_camera'),
            'enable_right_camera': LaunchConfiguration('enable_right_camera'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_head_camera'))
    )

    # 14. YOLO 视觉检测服务节点
    vision_service_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_vision_service'),
                'launch',
                'vision_service.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_vision_service'))
    )

    # 14.5 图像截取节点 (前端“图像截取”面板对应的 ROS 服务, 订阅三路相机缓存最新帧)
    select_image_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('select_image'),
                'launch',
                'select_image.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_select_image'))
    )

    # 15. ACT TensorRT 推理节点 (空 model_path 启动, 由任务引擎下发 set_model_path)
    act_inference_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_act_inference_cpp'),
                'launch',
                'act_inference.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_act_inference'))
    )

    # 16. ACT 推理任务结束条件监视器 (根据 set_model_path 自动加载对应 action 的结束条件)
    act_task_monitor_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_act_task_monitor'),
                'launch',
                'task_monitor.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_act_task_monitor'))
    )

    # 17. 人脸识别节点 (insightface, 启动后加载模型待命, 由 /face_recognition/control 服务控制启停)
    face_recognition_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('face_recognition'),
                'launch',
                'face_recognition.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_face_recognition'))
    )

    # 18. TTS 语音桥接节点 (仅 HTTP 转发+播放; tts-server 由 systemd 独立常驻)
    tts_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_tts'),
                'launch',
                'tts.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_tts'))
    )

    # 19. 灯带控制节点 (串口 → 全彩灯带控制器 → WS2812B)
    light_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_light_control'),
                'launch',
                'light_control.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_light'))
    )

    # 20. Pad 连接节点 (机器人=TCP server:5000, 平板=client, 收发单行 JSON)
    pad_link_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('qyh_pad_link'),
                'launch',
                'pad_link.launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('enable_pad_link'))
    )
        
    # # 16. Web视频服务节点
    # web_video_server_node = Node(
    #     package='web_video_server',
    #     executable='web_video_server',
    #     name='web_video_server',
    #     output='screen',
    #     parameters=[{
    #         'port': 8080,
    #         'server_threads': 8,
    #         'ros_threads': 8
    #     }],
    #     condition=IfCondition(LaunchConfiguration('enable_web_video'))
    # )
    
    # 创建LaunchDescription
    ld = LaunchDescription()
    
    # 添加所有声明的参数
    ld.add_action(declare_enable_tianji)
    ld.add_action(declare_enable_chassis)
    ld.add_action(declare_enable_task_engine)
    ld.add_action(declare_enable_lift)
    ld.add_action(declare_enable_gripper)
    ld.add_action(declare_enable_waist)
    ld.add_action(declare_enable_canfd_device)
    for name, (env, default) in _MOTOR_SCHEDULE_ARGUMENTS.items():
        ld.add_action(DeclareLaunchArgument(
            name, default_value=EnvironmentVariable(env, default_value=default),
        ))
    ld.add_action(declare_enable_vr)
    ld.add_action(declare_enable_bag_recorder)
    ld.add_action(declare_enable_head_camera)
    ld.add_action(declare_enable_left_camera)
    ld.add_action(declare_enable_right_camera)
    ld.add_action(declare_enable_vision_service)
    ld.add_action(declare_enable_select_image)
    ld.add_action(declare_enable_act_inference)
    ld.add_action(declare_enable_act_task_monitor)
    ld.add_action(declare_enable_face_recognition)
    ld.add_action(declare_enable_tts)
    ld.add_action(declare_enable_light)
    ld.add_action(declare_enable_pad_link)
    ld.add_action(declare_enable_auto_align)
    ld.add_action(declare_enable_gripper_vertical)
    # ld.add_action(declare_enable_web_video)
    
    # 添加所有节点和launch文件
    # 硬件控制节点
    ld.add_action(tianji_control_launch)      # 天机机械臂
    ld.add_action(chassis_control_launch)     # 底盘
    ld.add_action(can_motor_container_launch) # CAN 电机容器 (canfd_device + 升降 + 腰部)
    ld.add_action(end_effector_launch)        # 末端执行器: 普通夹爪 或 五指手 (据 GLOBAL_HAND_TYPE)

    # 五指手时额外启动 CANFD 透传桥 (vcan0/vcan1 <-> Tianji Marvin 末端通道)
    if use_omnihand:
        ld.add_action(eef_vcan_bridge_launch)

    # 任务引擎
    ld.add_action(task_engine_launch)
    
    # VR遥操作
    ld.add_action(vr_input_bridge_launch)
    ld.add_action(vr_teleop_launch)
    ld.add_action(vr_button_event_launch)
        
    # 数据录制
    ld.add_action(bag_recorder_launch)
    
    # 视觉系统
    ld.add_action(camera_launch)
    ld.add_action(TimerAction(
        period=12.0,
        actions=[vision_service_launch]
    ))
    # 图像截取节点 (轻量, 仅订阅话题+缓存, 随相机一起启动)
    ld.add_action(select_image_launch)

    # ACT 推理 + 结束条件监视器
    # 推理节点延迟 14s 启动, 给相机/视觉服务足够时间; 监视器延迟 15s, 晚于推理节点上线
    ld.add_action(TimerAction(
        period=14.0,
        actions=[act_inference_launch]
    ))
    ld.add_action(TimerAction(
        period=15.0,
        actions=[act_task_monitor_launch]
    ))

    # 人脸识别节点延迟 16s 启动，避开相机/视觉/推理节点的启动峰值负载
    ld.add_action(TimerAction(
        period=16.0,
        actions=[face_recognition_launch]
    ))

    # TTS 桥接节点 (轻量, 无需延迟; tts-server 已提前由 systemd 就绪)
    ld.add_action(tts_launch)

    # 灯带控制节点 (轻量, 串口打开失败不退出, 服务调用时才重连)
    ld.add_action(light_control_launch)

    # Pad 连接节点 (轻量, TCP server 监听 5000 等待平板接入)
    ld.add_action(pad_link_launch)
    
    # G3 URDF already contains the camera mount TFs, so there is no separate
    # camera_extrinsics_publisher here. Publishing the same child frames twice
    # would make TF consumers nondeterministic.
    # web_video_server 延迟15秒启动，等待所有摄像头准备好
    # (left: 0.1s, right: 5s, head: 10s，留5秒余量)
    # ld.add_action(TimerAction(
    #     period=15.0,
    #     actions=[web_video_server_node]
    # ))
    
    return ld
