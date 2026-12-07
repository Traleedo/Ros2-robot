"""系统监控节点：订阅全链路话题，聚合状态供验收与报告使用。

订阅：
- /scene/blocks   场景真值（调试对照）
- /vision/blocks  视觉检测结果
- /sorting/status 执行节点逐步状态
- /sorting/tasks  规划器下发的任务（计数）

发布：
- /system/summary （std_msgs/String）1Hz 发布一行 JSON 摘要

服务：
- /system/get_summary （GetStatus）返回 state=完成数、description=JSON
  复用 sorting_interfaces/srv/GetStatus，避免新增接口类型。

注意：本节点只读，不改变任何被监控节点的行为；真值话题仅作对照，
规划与执行链路本身不依赖它。
"""

import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from sorting_interfaces.msg import BlockArray, Task, TaskStatus
from sorting_interfaces.srv import GetStatus


class SystemMonitor(Node):
    def __init__(self):
        super().__init__("system_monitor")

        self._scene_count = 0
        self._vision_count = 0
        self._task_count = 0
        self._last_status = None
        self._success_count = 0
        self._failed_count = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._summary_pub = self.create_publisher(String, "/system/summary", qos)

        self.create_subscription(
            BlockArray, "/scene/blocks", self._cb_scene, 10)
        self.create_subscription(
            BlockArray, "/vision/blocks", self._cb_vision, 10)
        self.create_subscription(Task, "/sorting/tasks", self._cb_task, 10)
        self.create_subscription(
            TaskStatus, "/sorting/status", self._cb_status, 10)

        self._summary_srv = self.create_service(
            GetStatus, "/system/get_summary", self._on_summary)

        self._timer = self.create_timer(1.0, self._tick)
        self.get_logger().info("system_monitor ready")

    # ---------- 回调 ----------
    def _cb_scene(self, msg):
        self._scene_count = msg.total_count

    def _cb_vision(self, msg):
        self._vision_count = msg.total_count

    def _cb_task(self, msg):
        del msg
        self._task_count += 1

    def _cb_status(self, msg):
        self._last_status = msg
        if msg.state == TaskStatus.STATE_SUCCESS:
            self._success_count += 1
        elif msg.state == TaskStatus.STATE_FAILED:
            self._failed_count += 1

    def _on_summary(self, request, response):
        del request
        summary = self._build_summary()
        response.state = self._last_status.state if self._last_status else 0
        response.description = json.dumps(summary, ensure_ascii=False)
        response.completed_tasks = self._success_count
        response.total_tasks = self._task_count
        return response

    # ---------- 摘要 ----------
    def _build_summary(self):
        return {
            "scene_blocks": self._scene_count,
            "vision_blocks": self._vision_count,
            "tasks_issued": self._task_count,
            "tasks_succeeded": self._success_count,
            "tasks_failed": self._failed_count,
            "last_state": (self._last_status.state if self._last_status else 0),
            "last_message": (self._last_status.message if self._last_status else ""),
            "last_task_id": (self._last_status.task_id if self._last_status else 0),
        }

    def _tick(self):
        summary = self._build_summary()
        msg = String()
        msg.data = json.dumps(summary, ensure_ascii=False)
        self._summary_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SystemMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
