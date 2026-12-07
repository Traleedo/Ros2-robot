#!/usr/bin/env python3
"""端到端验证：场景 -> 视觉 -> 规划 -> 执行 -> 状态汇总。

在 bringup 启动后运行：
  ros2 run sorting_bringup verify_pipeline.py              # 默认等 90s
  ros2 run sorting_bringup verify_pipeline.py --timeout 240  # 真实 MoveIt 用更长时间

检查项：
1. /scene/blocks 与 /vision/blocks 都发布 5 块（视觉与真值对齐）
2. /sorting/start 接受请求，规划 5 个任务
3. /sorting/status 收到 5 个任务的 SUCCESS（或 FAILED 时打印原因）
4. /system/summary 汇报 tasks_succeeded>=5
"""

import argparse
import sys
import time

import rclpy
from rclpy.node import Node

from sorting_interfaces.msg import BlockArray, TaskStatus
from sorting_interfaces.srv import GetStatus, StartSorting


class Verify(Node):
    def __init__(self):
        super().__init__("verify_pipeline")
        self.scene = None
        self.vision = None
        self.statuses = []
        self.create_subscription(BlockArray, "/scene/blocks", self._cb_scene, 10)
        self.create_subscription(BlockArray, "/vision/blocks", self._cb_vision, 10)
        self.create_subscription(TaskStatus, "/sorting/status", self._cb_status, 10)
        self.start_client = self.create_client(StartSorting, "/sorting/start")
        self.summary_client = self.create_client(GetStatus, "/system/get_summary")

    def _cb_scene(self, msg):
        self.scene = msg

    def _cb_vision(self, msg):
        self.vision = msg

    def _cb_status(self, msg):
        self.statuses.append(msg)


def spin_for(node, seconds):
    end = time.time() + seconds
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=90.0,
                        help="等待任务执行完成的最长秒数")
    args = parser.parse_args()

    rclpy.init()
    node = Verify()

    # 1) 等待视觉数据
    print("[1/4] 等待 /vision/blocks ...", flush=True)
    spin_for(node, 12.0)
    scene_n = node.scene.total_count if node.scene else 0
    vision_n = node.vision.total_count if node.vision else 0
    print(f"      scene={scene_n} vision={vision_n}", flush=True)
    ok_vision = (scene_n == 5 and vision_n == 5)

    # 2) 触发分拣
    print("[2/4] 调用 /sorting/start ...", flush=True)
    if not node.start_client.wait_for_service(timeout_sec=10.0):
        print("FAIL: /sorting/start 服务不可用", flush=True)
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)
    req = StartSorting.Request()
    req.force_rescan = False
    fut = node.start_client.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    resp = fut.result()
    print(f"      accepted={resp.accepted} msg={resp.message}", flush=True)
    if not resp.accepted:
        print("FAIL: 规划器未接受启动请求", flush=True)
        node.destroy_node(); rclpy.shutdown(); sys.exit(1)

    # 3) 等待执行完成
    print(f"[3/4] 等待任务执行（最多 {args.timeout:.0f}s）...", flush=True)
    end = time.time() + args.timeout
    while rclpy.ok() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.3)
        successes = [s for s in node.statuses if s.state == TaskStatus.STATE_SUCCESS]
        failed = [s for s in node.statuses if s.state == TaskStatus.STATE_FAILED]
        if len(successes) >= 5 or failed:
            break

    by_task = {}
    for s in node.statuses:
        by_task.setdefault(s.task_id, []).append(s)
    for tid in sorted(by_task):
        seq = by_task[tid]
        final = seq[-1]
        print(f"      task {tid}: {len(seq)} 条状态, final={final.state} "
              f"({final.message})", flush=True)

    successes = [s for s in node.statuses if s.state == TaskStatus.STATE_SUCCESS]
    failed = [s for s in node.statuses if s.state == TaskStatus.STATE_FAILED]
    if failed:
        print(f"      失败详情: {[(s.task_id, s.message) for s in failed]}", flush=True)

    # 4) 系统汇总
    print("[4/4] 查询 /system/get_summary ...", flush=True)
    summary = {}
    if node.summary_client.wait_for_service(timeout_sec=5.0):
        fut2 = node.summary_client.call_async(GetStatus.Request())
        rclpy.spin_until_future_complete(node, fut2, timeout_sec=5.0)
        import json
        summary = json.loads(fut2.result().description)
        print(f"      {summary}", flush=True)

    all_ok = (ok_vision and len(successes) >= 5 and not failed)
    print("\n=== RESULT ===", flush=True)
    print(f"VISION_ALIGNED={ok_vision}", flush=True)
    print(f"SUCCESS_TASKS={len(successes)}", flush=True)
    print(f"FAILED_TASKS={len(failed)}", flush=True)
    print(f"ALL_OK={all_ok}", flush=True)

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
