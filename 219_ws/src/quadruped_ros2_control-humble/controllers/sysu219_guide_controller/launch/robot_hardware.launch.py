import os
import sys
import time
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, 
    OpaqueFunction, 
    RegisterEventHandler,
    TimerAction,
    LogInfo,
    ExecuteProcess
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def cpu_monitor_actions():
    prefix = Path(get_package_prefix('sysu219_guide_controller'))
    executable = prefix / 'lib' / 'sysu219_guide_controller' / 'sysu219_cpu_monitor'
    workspace = next((str(path.parent) for path in (prefix, *prefix.parents)
                      if path.name == 'install'), '')
    if not executable.is_file() or not os.environ.get('DISPLAY') or not workspace:
        return [LogInfo(msg='处理器监视：无图形桌面或监视程序不可用，已跳过窗口。')]
    return [ExecuteProcess(
        cmd=[str(executable), '--workspace', workspace, '--launch-pid', str(os.getpid())],
        name='sysu219_cpu_monitor',
        output='log',
        sigterm_timeout='2',
        sigkill_timeout='2',
    )]


def suspending_capture_setup():
    # Resolve the actual ROS installation independently of the terminal directory.
    prefix = Path(get_package_prefix('sysu219_guide_controller'))
    install = prefix if prefix.name == 'install' else prefix.parent
    if install.name != 'install':
        return {}, None
    workspace = install.parent
    project = workspace.parent if workspace.name == '219_ws' else workspace
    collector = project / 'collect_suspending.py'
    if not collector.is_file():
        return {}, None
    log_root = project / 'data' / 'ground_trials'
    controller = prefix / 'lib' / 'sysu219_guide_controller' / 'libsysu219_guide_controller.so'
    try:
        direct_output = b'SYSU219_SUSPENDING_LOG_ROOT' in controller.read_bytes()
    except OSError:
        direct_output = False
    if direct_output:
        return {'SYSU219_SUSPENDING_LOG_ROOT': str(log_root)}, None

    def follow(event, _context):
        return [ExecuteProcess(
            cmd=[sys.executable, '-B', '-u', str(collector), '--follow-pid', str(event.pid),
                 '--since-us', str(since_us)],
            name='suspending_capture',
            output='screen',
        )]

    since_us = time.time_ns() // 1000
    return {}, follow


def launch_setup(context, *args, **kwargs):
    package_description = context.launch_configurations['pkg_description']
    pkg_path = os.path.join(get_package_share_directory(package_description))

    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare(package_description),
            "config",
            "robot_control.yaml",
        ]
    )
    rl_policy_config = os.path.join(pkg_path, "config", "rl_policy.yaml")

    rviz_config_file = os.path.join(get_package_share_directory(package_description), "config", "visualize_urdf.rviz")

    # 继承启动终端加载好的 ROS overlay，适配内置及独立工作区。
    rviz = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_config_file, '--ros-args', '-r', '__node:=rviz_ocs2'],
        output='screen',
        additional_env={
            'LD_PRELOAD': '/usr/lib/x86_64-linux-gnu/libpthread.so.0',
            'LD_LIBRARY_PATH': f"{os.environ.get('LD_LIBRARY_PATH', '')}:/usr/lib/x86_64-linux-gnu:/opt/ros/humble/lib",
            'QT_QPA_PLATFORM': 'xcb'
        }
    )
    # 延迟8秒启动（确保硬件/控制器/ROS环境完全就绪）
    delayed_rviz = TimerAction(period=8.0, actions=[rviz])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'publish_frequency': 20.0,
                'use_tf_static': True,
                'robot_description': robot_description,
                'ignore_timestamp': True
            }
        ],
    )

    log_env, fallback_capture = suspending_capture_setup()
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_controllers, rl_policy_config],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        additional_env=log_env,
        output="both",
    )

    joint_state_publisher = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    imu_sensor_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["imu_sensor_broadcaster",
                   "--controller-manager", "/controller_manager"],
    )

    sysu219_guide_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["sysu219_guide_controller", "--controller-manager", "/controller_manager"],
    )

    capture_actions = []
    if fallback_capture is not None:
        capture_actions.append(RegisterEventHandler(OnProcessStart(
            target_action=controller_manager,
            on_start=fallback_capture,
        )))

    return [
        robot_state_publisher,
        *capture_actions,
        controller_manager,
        joint_state_publisher,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_publisher,
                on_exit=[imu_sensor_broadcaster],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=imu_sensor_broadcaster,
                on_exit=[sysu219_guide_controller],
            )
        ),
        delayed_rviz  # 自动启动RViz
    ]


def generate_launch_description():
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='sysu219_description',
        description='package for robot description'
    )

    return LaunchDescription([
        pkg_description,
        *cpu_monitor_actions(),
        OpaqueFunction(function=launch_setup),
    ])
