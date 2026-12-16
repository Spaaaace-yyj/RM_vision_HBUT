from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer, Node 

from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import Command, PythonExpression, LaunchConfiguration
from launch.conditions import IfCondition
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory

import os
import yaml


def generate_launch_description():

    use_serial = LaunchConfiguration('use_serial')
    use_sim_time = LaunchConfiguration('use_sim_time')
    debug_mode = LaunchConfiguration('debug_mode')
    ros_bag_mode = LaunchConfiguration('ros_bag_mode')
    tracker_overlay_debug = LaunchConfiguration('tracker_overlay_debug')
    use_mujoco = LaunchConfiguration('use_mujoco')
    outpost_v_yaw = LaunchConfiguration('outpost_v_yaw')
    outpost_spin_sign = LaunchConfiguration('outpost_spin_sign')
    outpost_mode = LaunchConfiguration('outpost_mode')
    
    declare_use_serial_cmd = DeclareLaunchArgument(
        'use_serial',
        default_value='True',
        description='Whether use serial port')
    declare_debug_mode_cmd = DeclareLaunchArgument(
        'debug_mode',
        default_value='False',
        description='Use aruco detector'
    )
    declare_ros_bag_cmd = DeclareLaunchArgument(
        'ros_bag_mode',
        default_value='False',
    )
    declare_tracker_overlay_debug_cmd = DeclareLaunchArgument(
        'tracker_overlay_debug',
        default_value='True',
        description='Whether start tracker debug overlay node'
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',        # 真车默认关，仿真/rosbag 时传 True
        description='Use /clock simulated time')
    declare_use_mujoco_cmd = DeclareLaunchArgument(
        'use_mujoco',
        default_value='False',
        description='MuJoCo 仿真模式：只启动 detector/tracker/overlay/gimbal_controller，'
                    '不启动相机、串口、robot_state_publisher、joint_state_publisher'
    )
    declare_outpost_v_yaw_cmd = DeclareLaunchArgument(
        'outpost_v_yaw',
        default_value='2.51327412287',
        description='前哨站转速先验 rad/s；仿真里要和 sim_outpost.yaml 的 outpost_angular_speed 一致')
    declare_outpost_spin_sign_cmd = DeclareLaunchArgument(
        'outpost_spin_sign',
        default_value='0.0',
        description='前哨站转向覆盖：0=自动判，1=逆时针，-1=顺时针；仿真方向对不上时手动指定')
    declare_outpost_mode_cmd = DeclareLaunchArgument(
        'outpost_mode',
        default_value='True',
        description='启动模式：True=前哨站，False=四板；运行时仍可被 /sim/outpost_enabled 切换')

    # params file path
    params_file = os.path.join(
        get_package_share_directory('bringup'), 'config', 'params.yaml')

    # load params for composable node
    with open(params_file, 'r') as f:
        camera_params = yaml.safe_load(f)['/mv_camera']['ros__parameters']
    with open(params_file, 'r') as f:
        detector_params = yaml.safe_load(f)['/armor_detector']['ros__parameters']
    with open(params_file, 'r') as f:
        processor_params = yaml.safe_load(f)['/armor_tracker']['ros__parameters']
    with open(params_file, 'r') as f:
        controller_params = yaml.safe_load(f)['/gimbal_controller']['ros__parameters']
    with open(params_file, 'r') as f:
        serial_params = yaml.safe_load(f)['/lc_serial_driver']['ros__parameters']
    with open(params_file, 'r') as f:
        video_params = yaml.safe_load(f)['/video_pub']['ros__parameters']

    # robot_description
    robot_description = Command(['xacro ', os.path.join(
        get_package_share_directory('rm_description'), 'urdf', 'gimbal_b3.urdf.xacro')])
        
    detector_node = ComposableNode(
        package='armor_detector',
        plugin='rm_auto_aim::ArmorDetectorNode',
        name='armor_detector',
        parameters=[detector_params, {'use_sim_time': use_sim_time}],
        extra_arguments=[{'use_intra_process_comms': True}],
        # arguments=['--ros-args', '--log-level', 'armor_detector:=DEBUG'],
    )

    # 相机和观测节点注册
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
                condition=IfCondition(PythonExpression(["not ", ros_bag_mode])),
                parameters=[camera_params, {'use_sensor_data_qos': False}],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
            detector_node
        ],
        condition=IfCondition(PythonExpression(
            ["not ", use_mujoco, " and not ", debug_mode, " and not ", ros_bag_mode])),
        output='screen',
    )

    video_detector_container = ComposableNodeContainer(
        name='video_detector_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='video_pub',
                plugin='video_pub::VideoPub',
                name='camera_node',
                parameters=[video_params],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
            detector_node
        ],
        output='screen',
    )

    # MuJoCo 仿真：相机/视频容器都不启动，单独起一个 detector 进程
    # 注意 detector_params 来自 params.yaml 的 /armor_detector；
    # 如果仿真发的是未压缩图像，把那里的 subscribe_compressed 改成 false
    mujoco_detector_node = Node(
        package='armor_detector',
        executable='armor_detector_node',
        name='armor_detector',
        output='screen',
        emulate_tty=True,
        parameters=[detector_params, {'use_sim_time': use_sim_time,
                                      'outpost_mode': outpost_mode,
                                      # 仿真灯条受渲染抗锯齿影响，长度比真车略短；放宽配对阈值。
                                      'armor.min_light_ratio': 0.6,
                                      # 仿真跑动态前哨站时关掉检测调试图，降低 1280x1024 高频发布开销。
                                      'debug': False}],
        condition=IfCondition(use_mujoco),
        arguments=['--ros-args', '--log-level', 'armor_detector:=INFO'],
    )

    # MuJoCo 仿真里 sim_autoaim.yaml 把 base 坐标系命名为 base_link；
    # 跟踪/弹道解算使用的 odom 必须位于 pitch 轴高度（base_link +0.12 yaw +0.14 pitch）。
    # 该静态 TF 只在仿真模式发布，真车由 robot_state_publisher 提供 odom。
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

    tracker_node = Node(
        package='armor_tracker',
        executable='armor_tracker_node',
        output='screen',
        emulate_tty=True,
        parameters=[processor_params, {'use_sim_time': use_sim_time,
                                      'outpost_mode': outpost_mode,
                                      'outpost_v_yaw': outpost_v_yaw,
                                      'outpost_spin_sign': outpost_spin_sign}],
        arguments=['--ros-args', '--log-level', 'armor_tracker:=INFO'],
    )

    tracker_overlay_node = Node(
        package='tracker_debug_overlay',
        executable='tracker_overlay_node',
        name='tracker_overlay_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'debug_image_topic': '/detector/result_img',
            'target_topic': '/tracker/target',
            'camera_info_topic': '/camera_info',
            'output_topic': '/debug/tracker_overlay_img',

            # 让节点自动用 camera_info.header.frame_id
            # 如果投影方向不对，再改成你的 optical frame，比如 camera_optical_frame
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
        condition=IfCondition(PythonExpression(
            ["not ", use_mujoco, " or ", tracker_overlay_debug])),
        arguments=['--ros-args', '--log-level', 'tracker_overlay_node:=INFO'],
    )

    gimbal_controller_node = Node(
        package='gimbal_controller',
        executable='gimbal_controller',
        name='gimbal_controller',
        output='screen',
        emulate_tty=True,
        parameters=[controller_params, {'use_sim_time': use_sim_time,
                                        'outpost_mode': outpost_mode,
                                        'sim_recenter_on_lost': True}],
    )
    
    serial_node = Node(
        package='lc_serial',
        executable='lc_serial_node',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[serial_params],
        condition=IfCondition(PythonExpression(
            ["not ", use_mujoco, " and ", use_serial])),
        arguments=['--ros-args', '--log-level', 'lc_serial:=INFO'],
    )
    # 如果要这个通讯把下面的延迟启动替换
    serial_test_node = Node(
        package='lc_serial_test',
        executable='lc_serial_test',
        namespace='',
        output='screen',
        emulate_tty=True,
        # parameters=[serial_params],
        condition=IfCondition(PythonExpression(
            ["not ", use_mujoco, " and ", use_serial])),
        arguments=['--ros-args', '--log-level', 'serial_test:=INFO'],
    )

    debug_aruco_detector = Node(
        package='aruco_detector',
        executable='aruco_detector',
        namespace='',
        output='screen',
        condition=IfCondition(debug_mode),
        arguments=['--ros-args', '--log-level', 'aruco_detector:=INFO'],
    )

    debug_dji_camera = Node(
        package='dji_action4_camera',
        executable='camera_node',
        namespace='',
        output='screen',
        condition=IfCondition(debug_mode),
        arguments=['--ros-args', '--log-level', 'camera_node:=INFO'],
    )
    
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'publish_frequency': 1000.0,
                     'use_sim_time': use_sim_time}],
        condition=IfCondition(PythonExpression(["not ", use_mujoco]))
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'rate': 600}],
        condition=IfCondition(PythonExpression(
            ["not ", use_mujoco, " and not ", use_serial]))
    )

    delay_serial_node = TimerAction(
        period=1.0,
        actions=[serial_node],
    )

    delay_tracker_node = TimerAction(
        period=1.5,
        actions=[tracker_node],
    )

    delay_controller_node = TimerAction(
        period=1.0,
        actions=[gimbal_controller_node],
    )

    delay_mujoco_detector_node = TimerAction(
        period=1.0,
        actions=[mujoco_detector_node],
    )

    return LaunchDescription([
        declare_use_serial_cmd,
        declare_debug_mode_cmd,
        declare_ros_bag_cmd,
        declare_use_sim_time_cmd,
        declare_use_mujoco_cmd,
        declare_tracker_overlay_debug_cmd,
        declare_outpost_v_yaw_cmd,
        declare_outpost_spin_sign_cmd,
        declare_outpost_mode_cmd,

        # 真车：相机 + detector 在同一个容器里（use_mujoco=False 时才启动）
        mv_camera_detector_container,
        # debug_dji_camera,
        # debug_aruco_detector,

        # video_detector_container,

        # use_mujoco=True 时单独启动的 detector
        delay_mujoco_detector_node,
        mujoco_odom_tf,

        robot_state_publisher,
        joint_state_publisher,

        # serial_node,
        delay_serial_node,
        delay_tracker_node,
        delay_controller_node,

        # debug
        tracker_overlay_node,
    ])