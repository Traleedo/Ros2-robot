"""启动 Gazebo 仿真环境并加载机械臂与控制器。

架构说明（2026-12-06 验证通过的配置）：
- gzserver 以无渲染模式运行（DISPLAY 置空）：物理仿真全速运行，
  不受远程 X 软件渲染拖累（远程渲染会让世界循环饿死、controller_manager
  永远初始化不完）。相机传感器需待 Xvfb 虚拟显示就绪后启用（server_display 参数）。
- gzclient 正常使用当前 DISPLAY 显示图形界面（纯视图端，不影响仿真速度）。
- 模型生成后自动加载三个控制器。

用法：
  ros2 launch sorting_description gazebo_spawn.launch.py
  ros2 launch sorting_description gazebo_spawn.launch.py server_display:=:1  # Xvfb 启用相机渲染
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sorting_description')
    xacro_file = os.path.join(pkg, 'urdf', 'sorting_arm.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'sorting_world.world')

    use_sim_time = LaunchConfiguration('use_sim_time')
    server_display = LaunchConfiguration('server_display')

    # 记录原始 DISPLAY，供 gzclient 恢复使用
    orig_display = os.environ.get('DISPLAY', '')

    robot_description = Command(['xacro ', xacro_file])

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gzserver.launch.py')
        ]),
        launch_arguments={
            'world': world_file,
            'extra_gazebo_args': '-r',   # 启动即运行，不暂停
        }.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gzclient.launch.py')
        ]),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'sorting_arm'],
        output='screen',
    )

    # 控制器在模型生成（controller_manager 就绪）后按序加载
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    load_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['panda_arm_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )
    load_gripper = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['panda_gripper_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    return LaunchDescription([
        # 远程/软件 X server（MobaXterm 等）兼容性：
        # QT_X11_NO_MITSHM 禁止 Qt 走 MIT-SHM 共享内存（跨主机 TCP X 会段错误 exit -11），
        # LIBGL_ALWAYS_SOFTWARE 强制 Mesa 软件渲染（远程 X 无硬件 GLX）。
        SetEnvironmentVariable('QT_X11_NO_MITSHM', '1'),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用仿真时钟'),
        DeclareLaunchArgument(
            'server_display', default_value='',
            description='gzserver 渲染显示（空=无渲染模式；":1"=Xvfb，启用相机）'),
        # gzserver：默认无渲染全速运行
        SetEnvironmentVariable('DISPLAY', server_display),
        gzserver,
        # gzclient：恢复原 DISPLAY 显示 GUI
        SetEnvironmentVariable('DISPLAY', orig_display),
        gzclient,
        rsp,
        spawn,
        RegisterEventHandler(
            OnProcessExit(target_action=spawn, on_exit=[load_jsb, load_arm, load_gripper])
        ),
    ])
