#!/bin/bash
# 健壮启动脚本：分步启动并轮询就绪，规避 gazebo 慢初始化导致的超时
# 用法: nohup bash /tmp/start_sim.sh > /tmp/start_sim_out.log 2>&1 &
source /opt/ros/humble/setup.bash
source ~/Ros2-robot/install/setup.bash
export DISPLAY=192.168.42.1:0.0
WS=~/Ros2-robot
LOG=/tmp/sim

echo "[start] $(date +%T) 启动 Gazebo 世界（gzserver 无渲染，仿真全速）" >> $LOG-status.log
env -u DISPLAY -u XAUTHORITY ros2 launch gazebo_ros gzserver.launch.py \
  world:=$WS/install/sorting_description/share/sorting_description/worlds/sorting_world.world \
  extra_gazebo_args:=-r \
  > $LOG-gazebo.log 2>&1 &
sleep 1
echo "[start] $(date +%T) 启动 Gazebo 图形界面（远程 X）" >> $LOG-status.log
ros2 launch gazebo_ros gzclient.launch.py >> $LOG-gazebo.log 2>&1 &

# 等待 spawn 服务就绪（最多 5 分钟）
ok=""
for i in $(seq 1 100); do
  if ros2 service list 2>/dev/null | grep -q '^/spawn_entity$'; then ok=1; break; fi
  sleep 3
done
if [ -z "$ok" ]; then
  echo "[fail] $(date +%T) /spawn_entity 服务 5 分钟未出现，放弃" >> $LOG-status.log
  exit 1
fi
echo "[ok] $(date +%T) Gazebo 就绪（等待 $((i*3)) 秒）" >> $LOG-status.log

# robot_state_publisher
xacro $WS/src/sorting_description/urdf/sorting_arm.urdf.xacro > /tmp/robot.urdf
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args -p use_sim_time:=true -p robot_description:="$(cat /tmp/robot.urdf)" \
  > $LOG-rsp.log 2>&1 &
RSP_PID=$!
sleep 2

# 生成机器人模型
ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity sorting_arm \
  > $LOG-spawn.log 2>&1
echo "[ok] $(date +%T) 机器人已生成" >> $LOG-status.log

# 依次加载控制器（spawner 自带重试，等 CM 就绪）
ros2 run controller_manager spawner joint_state_broadcaster \
  --controller-manager /controller_manager >> $LOG-status.log 2>&1
ros2 run controller_manager spawner panda_arm_controller \
  --controller-manager /controller_manager >> $LOG-status.log 2>&1
ros2 run controller_manager spawner panda_gripper_controller \
  --controller-manager /controller_manager >> $LOG-status.log 2>&1
echo "[done] $(date +%T) 三控制器加载完成" >> $LOG-status.log

# 保持 rsp 存活
wait $RSP_PID
