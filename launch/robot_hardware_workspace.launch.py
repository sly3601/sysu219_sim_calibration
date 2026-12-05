# Adapted from sly3601/219_ws commit 1a730c8a147fc08a91d95488110fb0d0a996d99e.
# See 219_ws/src/quadruped_ros2_control-humble/LICENSE (Apache-2.0).
import os
from pathlib import Path
from tempfile import TemporaryFile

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
from launch.event_handlers import OnProcessExit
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


def prepare_suspending_log_root():
    project = Path(__file__).resolve().parents[1]
    workspace_install = (project / "219_ws" / "install").resolve()
    prefix = Path(get_package_prefix("sysu219_guide_controller")).resolve()
    if not prefix.is_relative_to(workspace_install):
        raise RuntimeError(
            "当前控制器不在本工程的 219_ws/install。请在新终端加载本工程的安装环境后再启动真机。"
        )

    controller_library = prefix / "lib" / "sysu219_guide_controller" / "libsysu219_guide_controller.so"
    try:
        current_logger = b"SYSU219_SUSPENDING_LOG_ROOT" in controller_library.read_bytes()
    except OSError as exc:
        raise RuntimeError(f"无法读取控制器库 {controller_library}，请重新构建本工程的控制器包。") from exc
    if not current_logger:
        raise RuntimeError("当前控制器库没有项目内日志功能。请按 README 重新构建 sysu219_guide_controller。")

    log_root = project / "data" / "ground_trials"
    try:
        log_root.mkdir(parents=True, exist_ok=True)
        with TemporaryFile(dir=log_root) as probe:
            probe.write(b"ready")
            probe.flush()
    except OSError as exc:
        raise RuntimeError(f"真机日志目录不可写：{log_root}（{exc}）") from exc
    return log_root


def launch_setup(context, *args, **kwargs):
    log_root = prepare_suspending_log_root()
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

    # RViz uses the workspace environment sourced by the launching terminal.
    rviz = ExecuteProcess(
        cmd=['rviz2', '-d', rviz_config_file, '--ros-args', '-r', '__node:=rviz_ocs2'],
        output='screen',
        additional_env={
            'LD_PRELOAD': '/usr/lib/x86_64-linux-gnu/libpthread.so.0',
            'LD_LIBRARY_PATH': f"{os.environ.get('LD_LIBRARY_PATH', '')}:/usr/lib/x86_64-linux-gnu:/opt/ros/humble/lib",
            'QT_QPA_PLATFORM': 'xcb',
        },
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

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_controllers, rl_policy_config],
        additional_env={"SYSU219_SUSPENDING_LOG_ROOT": str(log_root)},
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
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

    return [
        LogInfo(msg=f"5 号真机日志保存目录：{log_root}"),
        robot_state_publisher,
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
