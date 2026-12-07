"""场景管理器：在 Gazebo 中生成 5 个分拣色块，并发布场景真值 /scene/blocks。

职责：
- 调用 gazebo_ros 的 /spawn_entity 生成 1 红、2 绿、2 蓝共 5 个色块
- 通过 /scene/spawn_blocks 服务重新生成（randomize 时固定随机种子，保证可复现）
- 通过 /scene/reset_scene 服务清除已生成色块
- 以 1Hz 发布 /scene/blocks（BlockArray），供调试和验收使用

注意：true value 仅用于调试/验收，正式规划只使用 vision_detector 的 /vision/blocks。
"""

import random

import rclpy
from geometry_msgs.msg import Pose
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sorting_interfaces.msg import Block, BlockArray
from sorting_interfaces.srv import ResetScene, SpawnBlocks


TABLE_TOP_Z = 0.405
WORLD_FRAME = "world"

COLORS = {
    Block.COLOR_RED: (0.85, 0.15, 0.15),
    Block.COLOR_GREEN: (0.15, 0.70, 0.20),
    Block.COLOR_BLUE: (0.15, 0.25, 0.85),
}

# (object_id, color, size_class, side_length_m, x, y)
# 紧凑排布在原料区中心附近，保证腕部相机在 OBSERVE_POSE 下一帧看全 5 块。
# 相邻间距 >= 0.09m（>最大块 0.07m），避免生成时碰撞弹开。
BLOCK_SPECS = [
    ("block_red_1",     Block.COLOR_RED,   Block.SIZE_STANDARD, 0.05, -0.50,  0.10),
    ("block_green_1",   Block.COLOR_GREEN, Block.SIZE_STANDARD, 0.05, -0.36,  0.10),
    ("block_green_2",   Block.COLOR_GREEN, Block.SIZE_STANDARD, 0.05, -0.43,  0.00),
    ("block_blue_large", Block.COLOR_BLUE, Block.SIZE_LARGE,    0.07, -0.55, -0.06),
    ("block_blue_small", Block.COLOR_BLUE, Block.SIZE_SMALL,    0.04, -0.40, -0.09),
]

# 观察位姿（弧度）：机械臂俯视左侧原料区，腕部相机一帧覆盖全部 5 块。
# 经 Gazebo 实测：相机落在 (-0.34, 0.18, 0.76)，光轴指向 (-0.33, 0.10)。
OBSERVE_POSE = [1.15, -1.35, 0.95, -2.45, 0.95, 1.15, 0.3]


def build_block_sdf(name, side, rgb):
    """生成一个可落地的立方体 SDF（含 visual/collision/inertia 与纯色材质）。"""
    mass = 250.0 * side ** 3
    inertia = mass * side * side / 6.0
    r, g, b = rgb
    s = f"{side:.4f}"
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>false</static>
    <link name="link">
      <inertial>
        <mass>{mass:.6f}</mass>
        <inertia>
          <ixx>{inertia:.8f}</ixx><iyy>{inertia:.8f}</iyy><izz>{inertia:.8f}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <visual name="visual">
        <geometry><box><size>{s} {s} {s}</size></box></geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>
        </material>
      </visual>
      <collision name="collision">
        <geometry><box><size>{s} {s} {s}</size></box></geometry>
        <surface>
          <friction>
            <ode>
              <mu>1.5</mu><mu2>1.5</mu2>
              <slip1>0.0</slip1><slip2>0.0</slip2>
            </ode>
          </friction>
          <contact>
            <ode>
              <kp>10000000.0</kp><kd>1.0</kd>
              <min_depth>0.001</min_depth><max_vel>0.0</max_vel>
            </ode>
          </contact>
        </surface>
      </collision>
    </link>
  </model>
</sdf>
"""


class SceneManager(Node):
    def __init__(self):
        super().__init__("scene_manager")

        self._blocks = []           # 已成功生成的 Block 真值
        self._names = []            # 已成功生成的 entity 名
        self._pending_delete = []   # [(name, future)]
        self._pending_spawn = []    # [(future, name, block)]
        self._pending_randomize = False
        self._busy = False
        self._observe_pending = False
        self._observe_timer = None
        self._observe_attempts = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._scene_pub = self.create_publisher(BlockArray, "/scene/blocks", qos)

        self._spawn_srv = self.create_service(
            SpawnBlocks, "/scene/spawn_blocks", self._on_spawn)
        self._reset_srv = self.create_service(
            ResetScene, "/scene/reset_scene", self._on_reset)

        self._spawn_client = self.create_client(SpawnEntity, "/spawn_entity")
        self._delete_client = self.create_client(DeleteEntity, "/delete_entity")
        self._arm_client = ActionClient(
            self, FollowJointTrajectory,
            "/panda_arm_controller/follow_joint_trajectory")
        self._list_ctrl_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers")

        self._timer = self.create_timer(0.2, self._tick)
        self._init_timer = self.create_timer(0.5, self._try_initial_spawn)

        self.get_logger().info("scene_manager ready")

    # ---------- 启动后自动等待 Gazebo 服务就绪并生成默认场景 ----------
    def _try_initial_spawn(self):
        if not self._spawn_client.service_is_ready():
            return
        self._init_timer.cancel()
        self.get_logger().info("Gazebo /spawn_entity ready, spawning default scene")
        self._start_spawn(False)

    # ---------- 服务回调 ----------
    def _on_spawn(self, request, response):
        if self._busy:
            response.success = False
            response.message = "scene_manager busy, retry later"
            return response
        self._start_spawn(request.randomize)
        response.success = True
        response.message = "spawn request queued"
        return response

    def _on_reset(self, request, response):
        del request  # clear_all 当前被忽略：始终清除本节点生成的所有色块
        self._names = []
        self._blocks = []
        self._pending_spawn = []
        self._pending_delete = []
        self._busy = False
        if self._delete_client.service_is_ready():
            for spec in BLOCK_SPECS:
                req = DeleteEntity.Request()
                req.name = spec[0]
                self._pending_delete.append(
                    (spec[0], self._delete_client.call_async(req)))
        response.success = True
        return response

    # ---------- 内部状态机 ----------
    def _start_spawn(self, randomize):
        self._pending_randomize = randomize
        self._pending_delete = []
        self._busy = True
        if not self._names:
            self._begin_spawn()
            return
        for name in list(self._names):
            req = DeleteEntity.Request()
            req.name = name
            self._pending_delete.append(
                (name, self._delete_client.call_async(req)))
        self.get_logger().info(f"deleting {len(self._pending_delete)} old blocks")

    def _begin_spawn(self):
        self._names = []
        self._blocks = []
        self._pending_spawn = []
        rng = random.Random(0)  # 固定种子，randomize=true 也可复现

        for name, color, size_class, side, x0, y0 in BLOCK_SPECS:
            x, y = x0, y0
            if self._pending_randomize:
                x += rng.uniform(-0.02, 0.02)
                y += rng.uniform(-0.02, 0.02)
            z = TABLE_TOP_Z + side / 2.0 + 0.002

            req = SpawnEntity.Request()
            req.name = name
            req.xml = build_block_sdf(name, side, COLORS[color])
            req.robot_namespace = ""
            req.reference_frame = ""
            req.initial_pose = Pose()
            req.initial_pose.position.x = float(x)
            req.initial_pose.position.y = float(y)
            req.initial_pose.position.z = float(z)
            req.initial_pose.orientation.w = 1.0

            block = Block()
            block.header = Header()
            block.header.stamp = self.get_clock().now().to_msg()
            block.header.frame_id = WORLD_FRAME
            block.object_id = name
            block.color = color
            block.size_class = size_class
            block.side_length_m = side
            block.confidence = 1.0
            block.pose.header = block.header
            block.pose.pose = req.initial_pose

            future = self._spawn_client.call_async(req)
            self._pending_spawn.append((future, name, block))

        self.get_logger().info(f"spawning {len(self._pending_spawn)} blocks")

    def _tick(self):
        if self._pending_delete:
            remaining = []
            for name, future in self._pending_delete:
                if not future.done():
                    remaining.append((name, future))
                    continue
                try:
                    resp = future.result()
                    if not resp.success:
                        self.get_logger().warn(f"delete failed: {name}")
                except Exception as exc:
                    self.get_logger().warn(f"delete error {name}: {exc}")
            self._pending_delete = remaining
            if not remaining and self._busy:
                self._begin_spawn()
            return

        if self._pending_spawn:
            remaining = []
            for future, name, block in self._pending_spawn:
                if not future.done():
                    remaining.append((future, name, block))
                    continue
                try:
                    resp = future.result()
                    if resp.success:
                        self._names.append(name)
                        self._blocks.append(block)
                    else:
                        self.get_logger().error(
                            f"spawn failed {name}: {resp.status_message}")
                except Exception as exc:
                    self.get_logger().error(f"spawn error {name}: {exc}")
            self._pending_spawn = remaining
            if not remaining:
                self._busy = False
                self.get_logger().info(f"scene ready: {len(self._blocks)} blocks")
                if self._blocks:
                    self._move_to_observe_pose()

        self._publish_blocks()

    def _move_to_observe_pose(self):
        """等到机械臂控制器 active 后，再下发俯视原料区的观察位姿。

        不能直接下发：色块生成完成时 controller 可能还在加载，
        JTC 会报 "Controller is not running" 而拒绝 goal。
        """
        if self._observe_pending:
            return
        self._observe_pending = True
        self._observe_attempts = 0
        self.get_logger().info("waiting for arm controller to become active...")
        self._observe_timer = self.create_timer(1.0, self._try_observe_pose)

    def _try_observe_pose(self):
        self._observe_attempts += 1
        if self._observe_attempts > 30:
            self.get_logger().warn("arm controller never became active, skip")
            self._observe_timer.cancel()
            return

        if not self._list_ctrl_client.service_is_ready():
            return

        future = self._list_ctrl_client.call_async(ListControllers.Request())
        future.add_done_callback(self._on_list_controllers)

    def _on_list_controllers(self, future):
        try:
            resp = future.result()
        except Exception:
            return
        active = any(
            c.name == "panda_arm_controller" and c.state == "active"
            for c in resp.controller)
        if not active:
            return

        self._observe_timer.cancel()
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = [f"panda_joint{i}" for i in range(1, 8)]
        point = JointTrajectoryPoint()
        point.positions = list(OBSERVE_POSE)
        point.time_from_start = Duration(seconds=4).to_msg()
        traj.points = [point]
        goal.trajectory = traj

        send_future = self._arm_client.send_goal_async(goal)
        send_future.add_done_callback(self._on_observe_goal)

    def _on_observe_goal(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn("observe pose goal rejected")
            return
        self.get_logger().info("moving arm to observe pose")

    def _publish_blocks(self):
        arr = BlockArray()
        arr.header = Header()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = WORLD_FRAME
        arr.blocks = list(self._blocks)
        arr.total_count = len(self._blocks)
        self._scene_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SceneManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
