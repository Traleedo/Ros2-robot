"""启动 Gazebo 仿真环境并加载机械臂与控制器。

流程：
1. 启动 Gazebo Classic，加载 sorting_world（工作台 + 原料区 + 分拣区）
2. xacro 展开 sorting_arm.urdf.xacro，robot_state_publisher 发布 TF
3. spawn_entity 将机械臂生成到仿真（基座经 world_joint 锚定台面，无需指定 z）
4. 模型生成完成后自动加载 joint_state_broadcaster 与两个轨迹控制器
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sorting_description')
    xacro_file = os.path.join(pkg, 'urdf', 'sorting_arm.urdf.xacro')
    world_file = os.path.join(pkg, 'worlds', 'sorting_world.world')

    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = Command(['xacro ', xacro_file])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('gazebo_ros'),
                         'launch', 'gazebo.launch.py')
        ]),
        launch_arguments={'world': world_file}.items()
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
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用仿真时钟'),
        DeclareLaunchArgument(
            'verbose', default_value='true',
            description='Gazebo 详细日志'),
        gazebo,
        rsp,
        spawn,
        RegisterEventHandler(
            OnProcessExit(target_action=spawn, on_exit=[load_jsb, load_arm, load_gripper])
        ),
    ])
