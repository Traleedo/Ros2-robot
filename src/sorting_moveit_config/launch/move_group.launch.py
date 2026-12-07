"""MoveIt2 move_group 启动：加载 URDF/SRDF/IK/规划器/控制器配置。

供 sorting_bringup 一键启动，也可单独运行：
  ros2 launch sorting_moveit_config move_group.launch.py

依赖 robot_description 由本文件用 xacro 现场展开（与 Gazebo 里的模型同源），
保证 MoveIt 的碰撞模型与实际仿真完全一致。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    cfg_dir = get_package_share_directory("sorting_moveit_config")
    desc_dir = get_package_share_directory("sorting_description")

    xacro_file = os.path.join(desc_dir, "urdf", "sorting_arm.urdf.xacro")
    srdf_file = os.path.join(cfg_dir, "config", "sorting_arm.srdf")
    kinematics_file = os.path.join(cfg_dir, "config", "kinematics.yaml")
    ompl_file = os.path.join(cfg_dir, "config", "ompl_planning.yaml")
    joint_limits_file = os.path.join(cfg_dir, "config", "joint_limits.yaml")
    controllers_file = os.path.join(cfg_dir, "config", "moveit_controllers.yaml")

    robot_description = {"robot_description": Command(["xacro ", xacro_file])}
    with open(srdf_file, "r", encoding="utf-8") as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}

    kinematics = _load_yaml(kinematics_file)
    ompl = _load_yaml(ompl_file)
    joint_limits = _load_yaml(joint_limits_file)
    controllers = _load_yaml(controllers_file)

    use_sim_time = LaunchConfiguration("use_sim_time")
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Use Gazebo /clock (true) or system time (false)")

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics,
            # 官方 MoveItConfigsBuilder 的布局：planning_pipelines 给出管线名
            # （即参数命名空间），管线 yaml 整体嵌套在该命名空间下。
            # 缺 planning_pipelines 时 move_group 找不到 ompl 管线，会退回
            # 第一个可用插件（CHOMP，只支持关节空间目标）。
            {"planning_pipelines": ["ompl"],
             "default_planning_pipeline": "ompl"},
            {"ompl": ompl},
            joint_limits,
            controllers,
            {"use_sim_time": use_sim_time},
            {"planning_scene_monitor.publish_geometry_updates": True},
            {"planning_scene_monitor.publish_state_updates": True},
            {"trajectory_execution.allowed_execution_duration_scaling": 1.5},
            {"trajectory_execution.allowed_goal_duration_margin": 0.5},
        ],
        arguments=["--ros-args", "--log-level", "info"],
    )

    return LaunchDescription([
        declare_use_sim_time,
        move_group_node,
    ])
