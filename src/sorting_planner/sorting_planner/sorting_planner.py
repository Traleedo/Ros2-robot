"""任务规划节点：把视觉检测结果翻译成有序的抓取放置任务队列。

输入：/vision/blocks（vision_detector 的检测结果，不读 /scene/blocks 真值）
输出：/sorting/tasks（Task 消息，每条是一个完整的搬运任务）

规则：
- 红色 1 块 → 直接投放到红区 (0.45, 0.28)
- 绿色 2 块 → 绿区 (0.45, 0) 堆叠，先底层后上层
- 蓝色 2 块 → 蓝区 (0.45, -0.28) 堆叠，大块底层、小块上层

Task.action 用 Python 常量（Task.msg 未定义常量）：
  ACTION_PICK = 1   仅抓取（备用）
  ACTION_PLACE = 2  抓取并放置（本节点生成的任务类型）
  ACTION_HOME = 3   回零位（备用）
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sorting_interfaces.msg import Block, BlockArray, Task
from sorting_interfaces.srv import DetectBlocks, GetStatus, StartSorting

ACTION_PICK = 1
ACTION_PLACE = 2
ACTION_HOME = 3

TABLE_TOP_Z = 0.405
WORLD_FRAME = "world"
PUBLISH_INTERVAL = 0.6  # 秒，逐条发布任务，便于执行节点逐个消费

# 分拣区中心（与 sorting_world.world 一致）
ZONE_XY = {
    Block.COLOR_RED: (0.45, 0.28),
    Block.COLOR_GREEN: (0.45, 0.0),
    Block.COLOR_BLUE: (0.45, -0.28),
}


class SortingPlanner(Node):
    def __init__(self):
        super().__init__("sorting_planner")

        self._latest_blocks = None
        self._queue = []
        self._queue_index = 0
        self._publish_timer = None
        self._state = 0  # 0 idle, 1 running, 2 done
        self._description = "idle"

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._task_pub = self.create_publisher(Task, "/sorting/tasks", qos)

        self.create_subscription(
            BlockArray, "/vision/blocks", self._cb_vision, 10)
        self._start_srv = self.create_service(
            StartSorting, "/sorting/start", self._on_start)
        self._status_srv = self.create_service(
            GetStatus, "/sorting/get_status", self._on_status)
        self._detect_client = self.create_client(
            DetectBlocks, "/vision/detect_blocks")

        self.get_logger().info("sorting_planner ready")

    # ---------- 回调 ----------
    def _cb_vision(self, msg):
        if msg.total_count == 5:
            self._latest_blocks = list(msg.blocks)

    def _on_start(self, request, response):
        if self._state == 1:
            response.accepted = False
            response.message = "planner busy, retry later"
            return response

        if request.force_rescan and self._detect_client.service_is_ready():
            req = DetectBlocks.Request()
            req.force_refresh = True
            self._detect_client.call_async(req)
            self.get_logger().info("triggered vision rescan")

        blocks = self._latest_blocks
        if not blocks:
            response.accepted = False
            response.message = "no vision blocks, wait for /vision/blocks"
            return response

        tasks = self._build_tasks(blocks)
        if not tasks:
            response.accepted = False
            response.message = "planning failed: unexpected block set"
            return response

        self._queue = tasks
        self._queue_index = 0
        self._state = 1
        self._description = f"publishing {len(tasks)} tasks"
        self._publish_timer = self.create_timer(
            PUBLISH_INTERVAL, self._publish_next)

        response.accepted = True
        response.message = f"queued {len(tasks)} tasks"
        self.get_logger().info(response.message)
        return response

    def _on_status(self, request, response):
        del request
        response.state = self._state
        response.description = self._description
        response.completed_tasks = self._queue_index
        response.total_tasks = len(self._queue)
        return response

    # ---------- 规划逻辑 ----------
    def _build_tasks(self, blocks):
        """按颜色分组，生成有序任务列表。"""
        groups = {}
        for b in blocks:
            groups.setdefault(b.color, []).append(b)

        # 必须恰好 红1 / 绿2 / 蓝2
        if (len(groups.get(Block.COLOR_RED, [])) != 1 or
                len(groups.get(Block.COLOR_GREEN, [])) != 2 or
                len(groups.get(Block.COLOR_BLUE, [])) != 2):
            self.get_logger().error(
                f"unexpected blocks: red={len(groups.get(Block.COLOR_RED, []))} "
                f"green={len(groups.get(Block.COLOR_GREEN, []))} "
                f"blue={len(groups.get(Block.COLOR_BLUE, []))}")
            return []

        tasks = []
        task_id = 0

        # 1. 红色：直接投放到红区
        red = groups[Block.COLOR_RED][0]
        task_id += 1
        tasks.append(self._make_task(
            task_id, red, Block.COLOR_RED, 0,
            f"pick red block and place into red zone"))

        # 2. 绿色：两块同尺寸，堆叠到绿区
        greens = groups[Block.COLOR_GREEN]
        greens.sort(key=lambda b: b.object_id)
        for layer, b in enumerate(greens):
            task_id += 1
            tasks.append(self._make_task(
                task_id, b, Block.COLOR_GREEN, layer,
                f"stack green block {b.object_id} at layer {layer+1}"))

        # 3. 蓝色：大块底层、小块上层
        blues = groups[Block.COLOR_BLUE]
        blues.sort(key=lambda b: b.side_length_m, reverse=True)
        for layer, b in enumerate(blues):
            task_id += 1
            tasks.append(self._make_task(
                task_id, b, Block.COLOR_BLUE, layer,
                f"stack blue {b.object_id} at layer {layer+1} "
                f"({'base' if layer == 0 else 'top'})"))

        return tasks

    def _make_task(self, task_id, block, color, layer, description):
        """生成一个 PLACE 任务：target 携带抓取位姿，place_pose 是目标位姿。"""
        zx, zy = ZONE_XY[color]
        side = block.side_length_m

        # 堆叠高度：底层 = 台面 + 半边长；上层 = 台面 + 下层边长 + 半边长
        # 同尺寸绿块用 side；蓝块上层用下层的大块边长
        if layer == 0:
            place_z = TABLE_TOP_Z + side / 2.0
        else:
            # 上层落点：以 0.05（绿）或大块边长（蓝）为下层高度
            lower_side = 0.05 if color == Block.COLOR_GREEN else 0.07
            place_z = TABLE_TOP_Z + lower_side + side / 2.0

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = WORLD_FRAME
        pose.pose.position.x = float(zx)
        pose.pose.position.y = float(zy)
        pose.pose.position.z = float(place_z)
        pose.pose.orientation.w = 1.0

        task = Task()
        task.task_id = task_id
        task.action = ACTION_PLACE
        task.target = block
        task.place_pose = pose
        task.description = description
        return task

    # ---------- 逐条发布 ----------
    def _publish_next(self):
        if self._queue_index >= len(self._queue):
            if self._publish_timer is not None:
                self._publish_timer.cancel()
            self._state = 2
            self._description = f"done: {len(self._queue)} tasks published"
            self.get_logger().info(self._description)
            return
        task = self._queue[self._queue_index]
        self._task_pub.publish(task)
        self.get_logger().info(
            f"task {task.task_id}/{len(self._queue)}: {task.description}")
        self._queue_index += 1

        # 发完最后一条就立即置为完成，避免状态查询滞后一个定时器周期
        if self._queue_index >= len(self._queue):
            if self._publish_timer is not None:
                self._publish_timer.cancel()
            self._state = 2
            self._description = f"done: {len(self._queue)} tasks published"
            self.get_logger().info(self._description)


def main(args=None):
    rclpy.init(args=args)
    node = SortingPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
