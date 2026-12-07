"""启动任务规划节点。"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="sorting_planner",
            executable="sorting_planner_node",
            name="sorting_planner",
            output="screen",
        ),
    ])
