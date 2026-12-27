# 重装机器人（42mm 大弹丸、重云台）前哨站吊射专用启动文件。
#
# 特点：
#   1. 完全独立于原 armor_launch.py 和 params.yaml —— 原文件不修改，本文件只读取它们做基础，
#      再深度合并 heavy_outpost_params.yaml 中的重装专用参数。
#   2. 只有显式运行本 launch（或手动把 outpost_heavy_mode 设为 true）才会进入重装自瞄。
#
# 仿真用法（MuJoCo 已先用重装场景配置启动）：
#   ros2 launch bringup armor_heavy_outpost_launch.py use_mujoco:=True use_sim_time:=True
#   ros2 launch bringup armor_heavy_outpost_launch.py use_mujoco:=True use_sim_time:=True heavy_stance_mode:=pitch_step
#
# 真车用法（接真相机与串口时）：
#   ros2 launch bringup armor_heavy_outpost_launch.py use_mujoco:=False use_sim_time:=False use_serial:=True

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def _deep_update(base, override):
    """把 override 递归合并进 base，避免覆盖同层其它已有参数。"""
    out = dict(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = _deep_update(out[k], v)
        else:
            out[k] = v
    return out


def generate_launch_description():
    use_serial = LaunchConfiguration('use_serial')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mujoco = LaunchConfiguration('use_mujoco')
    tracker_overlay_debug = LaunchConfiguration('tracker_overlay_debug')
    heavy_stance_mode = LaunchConfiguration('heavy_stance_mode')
    heavy_shoot_speed = LaunchConfiguration('heavy_shoot_speed')
    heavy_spin_sign = LaunchConfiguration('heavy_spin_sign')

    declare_args = [
        DeclareLaunchArgument('use_serial', default_value='False',
                              description='真车时是否启动串口节点（仿真默认 False）'),
        DeclareLaunchArgument('use_sim_time', default_value='True',
                              description='仿真必须 True；真车显式传 False'),
        DeclareLaunchArgument('use_mujoco', default_value='True',
                              description='True=MuJoCo 仿真（大写 True）；False=真车'),
        DeclareLaunchArgument('tracker_overlay_debug', default_value='False',
                              description='是否启动叠加可视化节点（默认关，省算力）'),
        DeclareLaunchArgument('heavy_stance_mode', default_value='fixed',
                              description='fixed=纯站桩不动云台；pitch_step=俯仰三档预瞄步进'),
        DeclareLaunchArgument('heavy_shoot_speed', default_value='16.5',
                              description='42mm 弹丸初速 m/s，须与模拟器 projectile_speed 一致（规则上限 16.5）'),
        DeclareLaunchArgument('heavy_spin_sign', default_value='0.0',
                              description='前哨站转向符号：0=自动判定，+1/-1=手动压死方向'),
    ]

    share_dir = get_package_share_directory('bringup')
    base_yaml = os.path.join(share_dir, 'config', 'params.yaml')
    heavy_yaml = os.path.join(share_dir, 'config', 'heavy_outpost_params.yaml')

    with open(base_yaml, 'r') as f:
        base_cfg = yaml.safe_load(f)
    with open(heavy_yaml, 'r') as f:
        heavy_cfg = yaml.safe_load(f)

    def merged_params(section):
        b = base_cfg.get(section, {}).get('ros__parameters', {})
        h = heavy_cfg.get(section, {}).get('ros__parameters', {})
        return _deep_update(b, h)

    camera_params = base_cfg['/mv_camera']['ros__parameters']
    detector_params = merged_params('/armor_detector')
    tracker_params = merged_params('/armor_tracker')
    controller_params = merged_params('/gimbal_controller')
    serial_params = base_cfg.get('/lc_serial_driver', {}).get('ros__parameters', {})

    # launch 参数覆盖（支持命令行动态指定预瞄策略/弹速/转向）
    controller_overrides = {
        'use_sim_time': use_sim_time,
        'outpost_heavy.stance_mode': heavy_stance_mode,
        'outpost_heavy.v0': ParameterValue(heavy_shoot_speed, value_type=float),
        'shoot_speed': ParameterValue(heavy_shoot_speed, value_type=float),
        'outpost_spin_sign': ParameterValue(heavy_spin_sign, value_type=float),
    }
    # 说明：重装独立回调同时发布仿真话题与 control/gimbal_control，并统一读取通用云台反馈变量
    # （仿真来自 /gimbal/yaw|pitch，真车来自 /gimbal_feed），因此无需改动 use_sim_interface 开关。
    controller_node_params = [
        controller_params,
        controller_overrides,
    ]

    robot_description = Command(['xacro ', os.path.join(
        get_package_share_directory('rm_description'), 'urdf', 'gimbal_b3.urdf.xacro')])

    # ---- 仿真专用节点 ----
    mujoco_detector_node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        name='armor_detector',
        output='screen',
        emulate_tty=False,
        parameters=[detector_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(use_mujoco),
        arguments=['--ros-args', '--log-level', 'armor_detector:=INFO'],
    )
    mujoco_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='mujoco_base_to_odom',
        output='screen',
        arguments=['--x', '0', '--y', '0', '--z', '0.26',
                   '--frame-id', 'base_link', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_mujoco),
    )

    # ---- 真车专用节点（use_mujoco=False 时启动）----
    detector_node = ComposableNode(
        package='armor_detector',
        plugin='rm_auto_aim::ArmorDetectorNode',
        name='armor_detector',
        parameters=[detector_params, {'use_sim_time': use_sim_time}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )
    mv_camera_detector_container = ComposableNodeContainer(
        name='camera_detector_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='mindvision_camera',
                plugin='mindvision_camera::MVCameraNode',
                name='camera_node',
                parameters=[camera_params, {'use_sensor_data_qos': False}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            detector_node,
        ],
        condition=IfCondition(PythonExpression(['not ', use_mujoco])),
        output='screen',
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'publish_frequency': 1000.0,
                     'use_sim_time': use_sim_time}],
        condition=IfCondition(PythonExpression(['not ', use_mujoco])),
    )
    serial_node = Node(
        package='lc_serial',
        executable='lc_serial_node',
        namespace='',
        output='screen',
        emulate_tty=False,
        parameters=[serial_params],
        condition=IfCondition(PythonExpression(
            ['not ', use_mujoco, ' and ', use_serial])),
    )

    # ---- 跟踪与控制（仿真/真车共用，参数已含重装开关）----
    tracker_node = Node(
        package='armor_tracker',
        executable='armor_tracker_node',
        name='armor_tracker',
        output='screen',
        emulate_tty=False,
        parameters=[tracker_params, {'use_sim_time': use_sim_time}],
    )
    gimbal_controller_node = Node(
        package='gimbal_controller',
        executable='gimbal_controller',
        name='gimbal_controller',
        output='screen',
        emulate_tty=False,
        parameters=controller_node_params,
    )
    tracker_overlay_node = Node(
        package='tracker_debug_overlay',
        executable='tracker_overlay_node',
        name='tracker_overlay_node',
        output='screen',
        emulate_tty=False,
        parameters=[{
            'debug_image_topic': '/detector/result_img',
            'target_topic': '/tracker/target',
            'camera_info_topic': '/camera_info',
            'output_topic': '/debug/tracker_overlay_img',
            'camera_frame_id': '',
            'small_armor_width': 0.135,
            'large_armor_width': 0.23,
            'armor_height': 0.125,
            'draw_rect': True,
            'draw_center': True,
            'draw_text': True,
            'tf_timeout_sec': 0.03,
            'sync_queue_size': 20,
        }, {'use_sim_time': use_sim_time}],
        condition=IfCondition(tracker_overlay_debug),
    )

    return LaunchDescription(
        declare_args + [
            mv_camera_detector_container,
            robot_state_publisher,
            mujoco_odom_tf,
            TimerAction(period=1.0, actions=[mujoco_detector_node]),
            TimerAction(period=1.0, actions=[serial_node]),
            TimerAction(period=1.5, actions=[tracker_node]),
            TimerAction(period=1.0, actions=[gimbal_controller_node]),
            tracker_overlay_node,
        ]
    )
