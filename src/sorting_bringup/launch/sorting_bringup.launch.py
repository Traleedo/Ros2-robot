"""全系统一键启动：Gazebo + 控制器 + 场景/视觉/规划/执行/监控（+ MoveIt2）。

用法
----
# 骨架联调（不启动 MoveIt，MotionExecutor 只打印步骤）：
ros2 launch sorting_bringup sorting_bringup.launch.py server_display:=:1

# 真实 MoveIt2 抓取放置（需 gzserver 渲染以驱动腕部相机）：
ros2 launch sorting_bringup sorting_bringup.launch.py server_display:=:1 simulate:=false

参数
----
- simulate       : true=MotionExecutor 模拟；false=MoveIt2 真实执行
- server_display : 传给 gazebo_spawn，空=无渲染；":1"=启用 RGBD 相机
- use_sim_time   : 全系统仿真时钟
- planning_time  : MoveIt 单次规划超时
- speed_scale    : MoveIt 轨迹速度缩放
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(pkg, launch_file, args=None, condition=None):
    kwargs = {}
    if condition is not None:
        kwargs["condition"] = condition
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory(pkg), "launch", launch_file)
        ]),
        launch_arguments=(args or {}).items(),
        **kwargs,
    )


def generate_launch_description():
    simulate = LaunchConfiguration("simulate")
    server_display = LaunchConfiguration("server_display")
    use_sim_time = LaunchConfiguration("use_sim_time")
    planning_time = LaunchConfiguration("planning_time")
    speed_scale = LaunchConfiguration("speed_scale")

    declare_simulate = DeclareLaunchArgument(
        "simulate", default_value="true",
        description="true=模拟执行；false=MoveIt2 真实抓取放置")
    declare_server_display = DeclareLaunchArgument(
        "server_display", default_value="",
        description="gzserver 渲染显示，启用相机时传 ':1'（Xvfb）")
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="仿真时钟")
    declare_planning_time = DeclareLaunchArgument(
        "planning_time", default_value="5.0", description="MoveIt 规划超时")
    declare_speed_scale = DeclareLaunchArgument(
        "speed_scale", default_value="0.35", description="MoveIt 速度缩放")

    # 1) Gazebo 仿真 + 机械臂模型 + 三个控制器
    gazebo = _include("sorting_description", "gazebo_spawn.launch.py", {
        "use_sim_time": use_sim_time,
        "server_display": server_display,
    })

    # 2) MoveIt2 move_group：仅真实执行模式（simulate=false）启动
    move_group = _include(
        "sorting_moveit_config", "move_group.launch.py",
        {"use_sim_time": use_sim_time},
        condition=UnlessCondition(simulate),
    )

    # 3) 业务节点
    # use_sim_time 必须下发到每个节点：TF/话题时间戳走 Gazebo /clock，
    # 漏传的节点用系统时钟，TF 查询会因时间外推失败而静默无输出。
    sim_time_params = [{"use_sim_time": use_sim_time}]
    scene_manager = Node(
        package="scene_manager", executable="scene_manager_node",
        name="scene_manager", output="screen",
        parameters=sim_time_params)
    vision_detector = Node(
        package="vision_detector", executable="vision_detector_node",
        name="vision_detector", output="screen",
        parameters=sim_time_params)
    sorting_planner = Node(
        package="sorting_planner", executable="sorting_planner_node",
        name="sorting_planner", output="screen",
        parameters=sim_time_params)
    motion_executor = Node(
        package="motion_executor", executable="motion_executor_node",
        name="motion_executor", output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "simulate": simulate,
            "planning_time": planning_time,
            "speed_scale": speed_scale,
        }])
    system_monitor = Node(
        package="system_monitor", executable="system_monitor_node",
        name="system_monitor", output="screen",
        parameters=sim_time_params)

    return LaunchDescription([
        declare_simulate,
        declare_server_display,
        declare_use_sim_time,
        declare_planning_time,
        declare_speed_scale,
        gazebo,
        scene_manager,
        vision_detector,
        sorting_planner,
        move_group,
        motion_executor,
        system_monitor,
    ])
