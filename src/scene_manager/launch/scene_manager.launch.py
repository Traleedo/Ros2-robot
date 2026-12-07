"""单独启动 scene_manager（一般应通过 sorting_bringup 统一启动）。"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='scene_manager',
            executable='scene_manager_node',
            name='scene_manager',
            output='screen',
        ),
    ])
