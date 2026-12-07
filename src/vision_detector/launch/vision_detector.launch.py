"""启动视觉检测节点。"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="vision_detector",
            executable="vision_detector_node",
            name="vision_detector",
            output="screen",
        ),
    ])
