# 项目长期记忆

## 项目背景
智能机器人系统课程项目：基于 ROS2 + Gazebo 的机械臂色块分拣仿真（截止 2026-12-27，砺儒云提交，学号+姓名命名压缩包 ≤100M）。需交付：设计分析报告（≥3000字，含节点通信图）、代码、带真人出镜的运行录像。

## 分拣规则（核心需求）
- 红组 1 块：识别颜色 → 直接投放红色分拣区
- 绿组 2 块同尺寸：堆叠放置绿色区
- 蓝组 2 块不同尺寸：大块在下、小块在上，堆叠蓝色区
- 至少 3 个核心 ROS2 节点，话题/服务通信

## 技术环境
- WSL2 + ROS2 Humble + Gazebo Classic 11.10.2（用户自建验证，本机 wsl.exe 被沙盒黑名单）
- Windows 仓库 D:/work/ros2-robot；WSL 工作区 ~/ros2_ws
- 机械臂：Franka Panda（moveit_resources_panda_description mesh），双指夹爪（Gazebo Classic 不支持 mimic，用 JTC 镜像指令）
- 相机：腕部 RGBD（/sorting_camera/image_raw、depth/image_raw、points）

## 包结构（9 包）
sorting_interfaces（msg/srv/action 已定义）| sorting_description（模型/世界/控制器，已闭环）| scene_manager / vision_detector / sorting_planner / motion_executor / system_monitor（空骨架待开发）| sorting_moveit_config | sorting_bringup

## 关键约定
- 台面顶 z=0.405，臂居中，原料区 x∈[-0.7,-0.2]，分拣区 x≈0.45（红 y=0.28 / 绿 y=0 / 蓝 y=-0.28）
- 控制器：panda_arm_controller（7 轴 JTC）、panda_gripper_controller（双指 JTC，0=闭合 0.04=全开）
- 冒烟测试：src/sorting_description/scripts/smoke_test.sh

## 进度
- [x] 架构与接口设计
- [x] 机器人建模闭环（2026-12-06，待用户 WSL 验证）
- [ ] 场景搭建（色块动态生成） → 视觉感知 → MoveIt2 规划执行 → 任务编排 → 集成测试/录像/报告
