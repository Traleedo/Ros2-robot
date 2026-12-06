#!/usr/bin/env bash
# Ubuntu/WSL 一键：清理进程 → 同步源码 → 构建 → 启动仿真
# 用法（在 WSL 任意目录执行）:
#   bash /mnt/d/work/ros2-robot/src/sorting_description/scripts/update_and_run.sh
set -euo pipefail

SRC="/mnt/d/work/ros2-robot/src"
WS="$HOME/Ros2-robot"

echo "== 1/4 清理旧进程 =="
pkill -f gzserver 2>/dev/null || true
pkill -f gzclient 2>/dev/null || true
pkill -f "ros2 launch" 2>/dev/null || true
sleep 1

echo "== 2/4 同步源码 D 盘 → ~/Ros2-robot =="
mkdir -p "$WS/src"
cp -r "$SRC"/. "$WS/src/"

echo "== 3/4 构建 sorting_description =="
cd "$WS"
colcon build --symlink-install --packages-select sorting_description
source "$WS/install/setup.bash"

echo "== 4/4 启动仿真 =="
echo "成功标志: 三个控制器 Loaded 并 active，无 'Box shape' 报错"
exec ros2 launch sorting_description gazebo_spawn.launch.py
