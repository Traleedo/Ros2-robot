"""启动运动执行节点（默认 simulate:=true，可切到真实 MoveIt2 执行）。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    simulate_arg = DeclareLaunchArgument(
        "simulate", default_value="true",
        description="true: 只打印执行步骤；false: MoveIt2 真实规划执行")
    planning_time_arg = DeclareLaunchArgument(
        "planning_time", default_value="5.0",
        description="MoveIt 单次规划超时（秒）")
    speed_scale_arg = DeclareLaunchArgument(
        "speed_scale", default_value="0.35",
        description="MoveIt 轨迹速度缩放（0~1，越小越慢越稳）")

    return LaunchDescription([
        simulate_arg,
        planning_time_arg,
        speed_scale_arg,
        Node(
            package="motion_executor",
            executable="motion_executor_node",
            name="motion_executor",
            output="screen",
            parameters=[{
                "simulate": LaunchConfiguration("simulate"),
                "planning_time": LaunchConfiguration("planning_time"),
                "speed_scale": LaunchConfiguration("speed_scale"),
            }],
        ),
    ])
