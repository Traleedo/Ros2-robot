#!/usr/bin/env bash
# 冒烟测试：验证机械臂仿真闭环（要求 gazebo_spawn.launch.py 已在另一终端运行）
# 用法: ./smoke_test.sh
set -euo pipefail

GREEN='\033[0;32m'; RED='\033[0;31m'; NC='\033[0m'
ok()   { echo -e "${GREEN}[PASS]${NC} $1"; }
fail() { echo -e "${RED}[FAIL]${NC} $1"; }

echo "== 1. 控制器状态 =="
ros2 control list_controllers || fail "controller_manager 未就绪"

echo "== 2. /joint_states 数据流（8 秒采样） =="
if timeout 8 ros2 topic echo /joint_states --once >/dev/null 2>&1; then
  ok "joint_states 正常发布"
else
  fail "joint_states 无输出"
fi

echo "== 3. 相机话题 =="
rgb_hz="$(timeout 20 ros2 topic hz /sorting_camera/image_raw --window 10 2>/dev/null || true)"
case "$rgb_hz" in
  *"average rate"*) ok "RGB 图像正常" ;;
  *) fail "图像话题无输出" ;;
esac

depth_hz="$(timeout 20 ros2 topic hz /sorting_camera/depth/image_raw --window 10 2>/dev/null || true)"
case "$depth_hz" in
  *"average rate"*) ok "深度图像正常" ;;
  *) fail "深度话题无输出" ;;
esac

echo "== 4. 下发测试轨迹（关节 1 转 0.5 rad，3 秒） =="
ros2 action send_goal /panda_arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [panda_joint1, panda_joint2, panda_joint3, panda_joint4,
   panda_joint5, panda_joint6, panda_joint7],
   points: [{positions: [0.5, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
             time_from_start: {sec: 3}}]}}" \
  && ok "轨迹执行成功" \
  || fail "轨迹执行失败"

echo "== 5. 夹爪开合测试（闭合到 0.01，2 秒） =="
ros2 action send_goal /panda_gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [panda_finger_joint1, panda_finger_joint2],
   points: [{positions: [0.01, 0.01], time_from_start: {sec: 2}}]}}" \
  && ok "夹爪动作成功" \
  || fail "夹爪动作失败"

echo "冒烟测试完成。若全部 PASS，则模型阶段（行业标准验收）已闭环。"
