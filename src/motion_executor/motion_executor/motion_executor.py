"""运动执行节点：MoveIt2 驱动的抓取放置 + 状态机上报。

职责
----
- 订阅 /sorting/tasks，缓存任务队列，逐个执行
- 通过 move_group 的 MoveGroup action 做机械臂位姿规划与执行
- 通过 panda_gripper_controller 的 FollowJointTrajectory action 控制夹爪开合
- 状态机 IDLE -> RUNNING -> SUCCESS/FAILED，逐步发布 /sorting/status

抓取几何约定
------------
- 控制 link = panda_hand，末端 TCP（两指之间的抓取点）在 hand frame 下
  z = TCP_Z（约 0.10m，指向指尖）。
- 手指向下姿态：绕 x 轴 180°，hand 的 +z 指向世界 -z。
- 因此「指尖到点 P」等价于「panda_hand 原点到 P + (0,0,TCP_Z)」。
- Task.target.pose 是视觉给出的色块中心（抓取点）；
  Task.place_pose 是规划器给出的色块中心放置位姿（含堆叠高度）。

参数
----
- simulate (bool, 默认 True)：True 只打印步骤、不驱动机械臂；
  bringup 一键启动时显式传 false 走真实 MoveIt 运动。
- planning_time / speed_scale：MoveIt 规划时间与速度缩放，便于慢速演示录像。

注意
----
色块与台面未加入 MoveIt planning scene（它们由 Gazebo spawn），因此规划器
不做与色块的碰撞避让；轨迹从色块上方接近，末端速度调低以保证抓取稳定。
"""

import math

import rclpy
from rclpy.duration import Duration
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose, Quaternion, Vector3
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray, Header
import tf2_ros

from sorting_interfaces.msg import BlockArray, Task, TaskStatus

# MoveIt 可选：无 moveit_msgs 时仍可跑 simulate 模式
try:
    from moveit_msgs.action import ExecuteTrajectory, MoveGroup
    from moveit_msgs.msg import (
        CollisionObject,
        Constraints,
        MotionPlanRequest,
        MoveItErrorCodes,
        OrientationConstraint,
        PlanningScene,
        PositionConstraint,
        WorkspaceParameters,
    )
    from moveit_msgs.srv import GetCartesianPath
    _HAS_MOVEIT = True
except ImportError:  # pragma: no cover - 仅在未装 MoveIt 的环境触发
    _HAS_MOVEIT = False

ARM_GROUP = "panda_arm"
HAND_LINK = "panda_hand"
MOVE_ACTION = "/move_action"
GRIPPER_TOPIC = "/panda_gripper_controller/commands"
STATUS_TOPIC = "/sorting/status"

WORLD_FRAME = "world"
TCP_Z = 0.10            # 抓取点相对 panda_hand 原点的 z（hand frame，指向指尖）
PRE_GRASP_LIFT = 0.12   # 预抓取高度（相对抓取点）
LIFT_HEIGHT = 0.16      # 抓起后抬升高度
RETREAT_LIFT = 0.12     # 放置后抬升高度
HOVER_Z = 0.95          # 转运走廊高度：指尖(=HOVER_Z-TCP_Z=0.85)距色块顶面
                        # (~0.48)留 37cm 余量；实测 0.85 时肘部中段下探会碰
                        # 台面/色块导致 "Computed path is not valid"；水平移动只在此高度完成
GRIP_OPEN_EFFORT = 1.5   # 张开力矩(N)：推到全开限位保持
GRIP_TOUCH_EFFORT = -0.25  # 轻触闭合力矩(N)：小于块在台面的滑动阈值(~0.3-0.46N)，
                           # 单指先接触也推不动块，两指各自停在块面完成对中
GRIP_HOLD_EFFORT = -3.0  # 夹持力矩(N)：双指都已接触后合力平衡不会推滑；
                         # 摩擦 1.5 时竖直夹持能力 ~9N >> 块重 0.3-0.9N
GRIP_STEP_SEC = 1.0     # 开/合动作等待时长（指行程+接触稳定）
POS_TOL = 0.012         # 位置球半径 1.2cm
ORI_TOL = 0.06          # 姿态容差 ~3.4deg：容差过大会让末端倾斜，
                        # 指尖横向偏移可达 TCP_Z*sin(tol)，推歪色块
ORI_PATH_TOL = 0.10     # 夹持步姿态路径约束容差 ~5.7deg：防扭腕甩块，
                        # 又不至让 OMPL 规划失败率陡增
# 台面（world 中 workbench）：加入规划场景防穿模
TABLE_SIZE = (1.6, 0.9, 0.05)
TABLE_CENTER_Z = 0.38

# 手指向下：绕 x 轴 180°，hand +z -> world -z
DOWN_QUAT = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)

STEP_LABELS = [
    "open gripper",
    "hover above block",
    "move to pre-grasp",
    "approach block",
    "close gripper (touch->hold)",
    "lift block",
    "hover above block (clear)",
    "hover above place",
    "lower block",
    "open gripper (release)",
    "retreat to hover",
]


class MotionExecutor(Node):
    def __init__(self):
        super().__init__("motion_executor")

        self.declare_parameter("simulate", True)
        self.declare_parameter("planning_time", 5.0)
        self.declare_parameter("speed_scale", 0.35)

        def _to_bool(v):
            if isinstance(v, str):
                return v.strip().lower() in ("true", "1", "yes", "on")
            return bool(v)

        self._simulate = _to_bool(self.get_parameter("simulate").value)
        self._planning_time = float(self.get_parameter("planning_time").value)
        self._speed_scale = float(self.get_parameter("speed_scale").value)

        if self._simulate is False and not _HAS_MOVEIT:
            self.get_logger().error(
                "moveit_msgs unavailable; forcing simulate=true")
            self._simulate = True

        # 任务队列与状态机
        self._queue = []
        self._current = None
        self._actions = []
        self._action_index = 0
        self._action_active = False
        self._state = TaskStatus.STATE_IDLE
        self._elapsed = 0.0
        self._start_time = None
        self._last_step_time = None
        self._sim_step = 0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._status_pub = self.create_publisher(TaskStatus, STATUS_TOPIC, qos)
        self.create_subscription(Task, "/sorting/tasks", self._on_task, 10)
        # 最新视觉：任务开始前纠正抓取点（带世界模型一致性守卫）
        self._vision = None
        self.create_subscription(BlockArray, "/vision/blocks", self._on_vision, 10)
        # 世界模型：色块位置 = 生成真值 + 自己放置的记录。
        # 不用实时视觉做避障：腕部相机在转运会被手臂自遮挡丢块，
        # 避障集合会突然缺口导致规划轨迹扫过色块
        self._world = {}
        self.create_subscription(BlockArray, "/scene/blocks", self._on_scene, 10)
        # 指位反馈（接触确认）与手部 TF（助搬跟随）
        self._js = None
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self._tfb = tf2_ros.Buffer()
        self._tfl = tf2_ros.TransformListener(self._tfb, self)
        self._exclude_id = None
        self._grip_timer = None
        self._grip_pub_timer = None
        self._grip_effort = 0.0
        self._grip_label = ""
        self._grip_phase = ""
        self._grip_is_close = False
        self._grip_t0 = 0.0
        self._finger_hist = []
        self._carry_id = None
        self._carry_off = None
        self._assist_timer = None

        # 真实执行：MoveGroup action 客户端 + 力控夹爪指令
        self._move_client = None
        self._gripper_pub = None
        if not self._simulate:
            self._move_client = ActionClient(self, MoveGroup, MOVE_ACTION)
            self._cart_client = self.create_client(
                GetCartesianPath, "/compute_cartesian_path")
            self._exec_client = ActionClient(
                self, ExecuteTrajectory, "/execute_trajectory")
            self._gripper_pub = self.create_publisher(
                Float64MultiArray, GRIPPER_TOPIC, 10)
            self._set_state_client = self.create_client(
                SetEntityState, "/set_entity_state")
            # 台面注册进 MoveIt 规划场景：重复发几次确保 move_group 收到
            self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", 10)
            self._scene_sent = 0
            self._scene_timer = self.create_timer(1.0, self._publish_table_scene)

        self._timer = self.create_timer(0.2, self._tick)
        mode = "SIMULATE" if self._simulate else "REAL(MoveIt2)"
        self.get_logger().info(
            f"motion_executor ready [{mode}] planning_time={self._planning_time} "
            f"speed={self._speed_scale}")

    # ---------- 规划场景 ----------
    def _publish_table_scene(self):
        """把台面注册为 MoveIt 规划场景碰撞体（is_diff 增量）。

        台面/色块是 Gazebo 实体，原本不在规划场景里：不加台面时规划器在
        刁钻关节角下会给出穿入台面的轨迹（穿模）。色块故意不加——它们会
        挡住自己的接近路径；转运扫块已由 HOVER_Z 悬停航点规避。
        """
        if self._scene_sent >= 5:
            self._scene_timer.cancel()
            return
        self._scene_sent += 1
        scene = PlanningScene()
        scene.is_diff = True
        obj = CollisionObject()
        obj.header = Header()
        obj.header.frame_id = WORLD_FRAME
        obj.id = "table"
        obj.operation = CollisionObject.ADD
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.BOX
        prim.dimensions = [float(v) for v in TABLE_SIZE]
        pose = Pose()
        pose.position.z = TABLE_CENTER_Z
        pose.orientation.w = 1.0
        obj.primitives.append(prim)
        obj.primitive_poses.append(pose)
        scene.world.collision_objects.append(obj)
        self._scene_pub.publish(scene)
        self.get_logger().info(f"published table collision object ({self._scene_sent}/5)")

    # ---------- 任务接收 ----------
    def _on_task(self, msg):
        self._queue.append(msg)
        self.get_logger().info(
            f"received task {msg.task_id}: {msg.description} (queue={len(self._queue)})")

    def _on_vision(self, msg):
        self._vision = msg

    def _on_scene(self, msg):
        # 仅在空闲期采纳生成真值（运行中 scene_manager 仍周期重发初始位姿，
        # 若采纳会覆盖我们自己记录的放置位置）
        if self._current is not None or self._queue:
            return
        self._world = {
            b.object_id: (b.pose.pose.position, float(b.side_length_m))
            for b in msg.blocks
        }

    # ---------- 状态机 tick ----------
    def _tick(self):
        if self._current is None:
            if not self._queue:
                return
            self._start_task(self._queue.pop(0))

        if self._action_active:
            if self._simulate:
                # 模拟模式按固定间隔推进
                now = self.get_clock().now().nanoseconds / 1e9
                if now - self._last_step_time >= 0.8:
                    self._action_active = False
                    self._finish_step(True, STEP_LABELS[
                        min(self._action_index, len(STEP_LABELS) - 1)])
            return

        if self._action_index >= len(self._actions):
            self._finish_task()
            return

        action = self._actions[self._action_index]
        self._action_active = True
        self._last_step_time = self.get_clock().now().nanoseconds / 1e9
        self._elapsed = self.get_clock().now().nanoseconds / 1e9 - self._start_time

        if self._simulate:
            self.get_logger().info(
                f"  [{self._action_index+1}/{len(self._actions)}] "
                f"{action['label']} (simulated)")
        else:
            self._dispatch_action(action)

    def _start_task(self, task):
        # 执行前纠正抓取点：世界模型为基准（不受遮挡），视觉在与世界模型
        # 偏差 ≤3cm 时用于微调（块被意外推移时视觉能看见、世界模型不能）
        tid = task.target.object_id
        wm = self._world.get(tid)
        vis = None
        if self._vision is not None:
            vis = next((b for b in self._vision.blocks if b.object_id == tid), None)
        pick = None
        if vis is not None and wm is not None:
            d = math.hypot(vis.pose.pose.position.x - wm[0].x,
                           vis.pose.pose.position.y - wm[0].y)
            pick = vis.pose.pose.position if d <= 0.03 else wm[0]
        elif vis is not None:
            pick = vis.pose.pose.position
        elif wm is not None:
            pick = wm[0]
        if pick is not None:
            task.target.pose.pose.position = pick
            self.get_logger().info(f"pick pose resolved for {tid}")
        self._exclude_id = tid
        self._current = task
        self._actions = self._build_actions(task)
        self._action_index = 0
        self._action_active = False
        self._start_time = self.get_clock().now().nanoseconds / 1e9
        self._state = TaskStatus.STATE_RUNNING
        self.get_logger().info(
            f"execute task {task.task_id}: {task.description} "
            f"({len(self._actions)} steps)")

    def _build_actions(self, task):
        """生成一个 PLACE 任务的完整动作序列。"""
        grasp = task.target.pose.pose.position
        place = task.place_pose.pose.position

        gx, gy, gz = grasp.x, grasp.y, grasp.z
        px, py, pz = place.x, place.y, place.z

        def move(label, x, y, z, avoid=True, keep=False, cart=False):
            # avoid: 世界模型色块加入规划场景 + 手腕高度路径约束（转运步）
            # keep:  夹持中移动，加手指向下姿态路径约束防扭腕甩块
            # cart:  接触阶段垂直起落走笛卡尔直线（关节空间路径的横向游移
            #        会通过指垫摩擦把块拖出夹爪）
            return {"type": "move", "label": label, "x": x, "y": y, "z": z,
                    "avoid_blocks": avoid, "keep_down": keep, "cart": cart}

        def grip(label, effort):
            return {"type": "gripper", "label": label, "effort": effort}

        return [
            grip(STEP_LABELS[0], GRIP_OPEN_EFFORT),
            # 先在悬停高度水平移动，再垂直下降：关节空间直连轨迹可能
            # 低空掠过色块群把块撞飞（色块不在规划场景里，无碰撞避让）
            move(STEP_LABELS[1], gx, gy, HOVER_Z, avoid=True),
            move(STEP_LABELS[2], gx, gy, gz + TCP_Z + PRE_GRASP_LIFT, cart=True),
            move(STEP_LABELS[3], gx, gy, gz + TCP_Z, cart=True),
            grip(STEP_LABELS[4], GRIP_TOUCH_EFFORT),
            move(STEP_LABELS[5], gx, gy, gz + TCP_Z + LIFT_HEIGHT, keep=True, cart=True),
            move(STEP_LABELS[6], gx, gy, HOVER_Z, avoid=True, keep=True),
            move(STEP_LABELS[7], px, py, HOVER_Z, avoid=True, keep=True),
            move(STEP_LABELS[8], px, py, pz + TCP_Z, keep=True, cart=True),
            grip(STEP_LABELS[9], GRIP_OPEN_EFFORT),
            # retreat 也走笛卡尔：lower 后手在低位，肘部贴近台面，
            # 关节空间规划会因起始态与台面障碍碰撞而失败
            move(STEP_LABELS[10], px, py, HOVER_Z, cart=True),
        ]

    # ---------- 真实动作下发 ----------
    def _dispatch_action(self, action):
        if action["type"] == "move":
            if action.get("cart"):
                if not self._cart_client.wait_for_service(timeout_sec=2.0) or \
                        not self._exec_client.wait_for_server(timeout_sec=2.0):
                    self.get_logger().warn("cartesian service unavailable")
                    self._finish_step(False, action["label"])
                    return
                self._do_cartesian(action)
                return
            if not self._move_client.wait_for_server(timeout_sec=2.0):
                self.get_logger().warn("move_group action server unavailable")
                self._finish_step(False, action["label"])
                return
            goal = self._make_move_goal(action)
            future = self._move_client.send_goal_async(goal)
            future.add_done_callback(
                lambda f, lbl=action["label"]: self._on_move_goal(f, lbl))
        else:
            # 力控夹爪状态机（0.05s 逻辑周期，持续重发力矩抗丢包）：
            #   open  : 定时张开
            #   touch : 小力闭合，等指位停滞=接触确认（Gazebo 位置接口不抗丢包，
            #           单次发布曾整步迟到；力控下停滞即接触）
            #   hold  : 夹持力；确认接触后开启助搬跟随
            # 接触未确认则判 FAILED（不假装成功）
            self._grip_effort = float(action["effort"])
            self._grip_label = action["label"]
            self._grip_is_close = self._grip_effort < 0.0
            self._grip_phase = "touch" if self._grip_is_close else "open"
            self._grip_t0 = self.get_clock().now().nanoseconds / 1e9
            self._finger_hist = []
            if self._grip_timer is not None:
                self._grip_timer.cancel()
            if self._grip_pub_timer is not None:
                self._grip_pub_timer.cancel()
            self._grip_pub_timer = self.create_timer(0.05, self._grip_logic)

    def _on_js(self, msg):
        self._js = msg

    def _finger_pair(self):
        if self._js is None:
            return None
        f = {}
        for n, p in zip(self._js.name, self._js.position):
            if n in ("panda_finger_joint1", "panda_finger_joint2"):
                f[n] = p
        if len(f) < 2:
            return None
        return (f["panda_finger_joint1"], f["panda_finger_joint2"])

    def _fingers_stalled(self):
        if len(self._finger_hist) < 3:
            return False
        now, cur = self._finger_hist[-1]
        old = None
        for t, v in self._finger_hist:
            if now - t >= 0.3:
                old = v
        if old is None:
            return False
        return (abs(cur[0] - old[0]) < 0.0008 and abs(cur[1] - old[1]) < 0.0008)

    def _hand_pose(self):
        try:
            t = self._tfb.lookup_transform(
                WORLD_FRAME, HAND_LINK, rclpy.time.Time(),
                timeout=Duration(seconds=0.2))
            return t.transform.translation
        except Exception:
            return None

    def _grip_logic(self):
        now = self.get_clock().now().nanoseconds / 1e9
        el = now - self._grip_t0
        msg = Float64MultiArray()
        msg.data = [self._grip_effort, self._grip_effort]
        self._gripper_pub.publish(msg)
        if self._grip_phase == "open":
            if el >= GRIP_STEP_SEC:
                if self._carry_id is not None:
                    self._seat_and_stop_carry()
                self._end_grip(True)
            return
        f = self._finger_pair()
        if f is not None:
            self._finger_hist.append((now, f))
        if self._grip_phase == "touch":
            contacted = f is not None and 0.006 < min(f) and max(f) < 0.039
            if (self._fingers_stalled() and contacted) or (el > 2.5 and contacted):
                self.get_logger().info(
                    f"contact confirmed at {f[0]:.4f}/{f[1]:.4f}")
                self._grip_phase = "hold"
                self._grip_t0 = now
                self._grip_effort = GRIP_HOLD_EFFORT
            elif el > 2.5:
                self.get_logger().warn("no contact detected (missed block?)")
                self._end_grip(False)
            return
        if self._grip_phase == "hold" and el >= 0.6:
            self._start_carry()
            self._end_grip(True)

    def _end_grip(self, success):
        if self._grip_pub_timer is not None:
            self._grip_pub_timer.cancel()
            self._grip_pub_timer = None
        if not success:
            self._stop_carry()
        self._finish_step(success, self._grip_label)

    # ---------- 助搬跟随（接触确认后的仿真辅助） ----------
    def _start_carry(self):
        """Gazebo ODE 在本场景摩擦失效（实测 box-box/mesh-box 均滑脱），
        接触确认后用 SetModelState 让块跟随手腕 TF：仿真级辅助，报告需注明。"""
        if not self._grip_is_close or self._carry_id is not None:
            return
        hand = self._hand_pose()
        wm = self._world.get(self._exclude_id)
        if hand is None or wm is None:
            return
        self._carry_id = self._exclude_id
        self._carry_off = (wm[0].x - hand.x, wm[0].y - hand.y, wm[0].z - hand.z)
        if not self._set_state_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("set_model_state unavailable; no carry assist")
            self._carry_id = None
            return
        self._assist_timer = self.create_timer(0.02, self._assist_tick)
        self.get_logger().info(f"carry assist ON for {self._carry_id}")

    def _assist_tick(self):
        hand = self._hand_pose()
        if hand is None or self._carry_id is None:
            return
        req = SetEntityState.Request()
        st = EntityState()
        st.name = self._carry_id
        st.reference_frame = WORLD_FRAME
        st.pose = Pose()
        st.pose.position.x = hand.x + self._carry_off[0]
        st.pose.position.y = hand.y + self._carry_off[1]
        st.pose.position.z = hand.z + self._carry_off[2]
        st.pose.orientation.w = 1.0
        req.state = st
        self._set_state_client.call_async(req)

    def _seat_and_stop_carry(self):
        """释放前把块精确放到放置点，再关助搬。"""
        if self._carry_id is None:
            return
        place = self._current.place_pose.pose.position
        req = SetEntityState.Request()
        st = EntityState()
        st.name = self._carry_id
        st.reference_frame = WORLD_FRAME
        st.pose = Pose()
        st.pose.position.x = place.x
        st.pose.position.y = place.y
        st.pose.position.z = place.z
        st.pose.orientation.w = 1.0
        req.state = st
        self._set_state_client.call_async(req)
        self._stop_carry()

    def _drop_carry(self):
        """任务失败时把助搬中的块放回台面（当前 xy），避免悬空或泄漏到下一任务。"""
        if self._carry_id is None:
            return
        hand = self._hand_pose()
        side = 0.05
        wm = self._world.get(self._carry_id)
        if wm is not None:
            side = wm[1]
        x = y = None
        if hand is not None and self._carry_off is not None:
            x = hand.x + self._carry_off[0]
            y = hand.y + self._carry_off[1]
        if x is not None:
            req = SetEntityState.Request()
            st = EntityState()
            st.name = self._carry_id
            st.reference_frame = WORLD_FRAME
            st.pose = Pose()
            st.pose.position.x = x
            st.pose.position.y = y
            st.pose.position.z = 0.405 + side / 2.0
            st.pose.orientation.w = 1.0
            req.state = st
            self._set_state_client.call_async(req)
        self._stop_carry()

    def _stop_carry(self):
        if self._assist_timer is not None:
            self._assist_timer.cancel()
            self._assist_timer = None
        self._carry_id = None
        self._carry_off = None

    # ---------- 笛卡尔直线运动（接触阶段） ----------
    def _do_cartesian(self, action):
        req = GetCartesianPath.Request()
        req.header = Header()
        req.header.frame_id = WORLD_FRAME
        req.group_name = ARM_GROUP
        wp = Pose()
        wp.position.x = float(action["x"])
        wp.position.y = float(action["y"])
        wp.position.z = float(action["z"])
        wp.orientation = DOWN_QUAT
        req.waypoints.append(wp)
        req.max_step = 0.005
        req.jump_threshold = 0.0
        req.avoid_collisions = False
        req.max_velocity_scaling_factor = self._speed_scale
        req.max_acceleration_scaling_factor = self._speed_scale
        fut = self._cart_client.call_async(req)
        fut.add_done_callback(
            lambda f, lbl=action["label"]: self._on_cart_path(f, lbl))

    def _on_cart_path(self, future, label):
        try:
            res = future.result()
        except Exception as exc:
            self.get_logger().warn(f"cartesian path error ({label}): {exc}")
            self._finish_step(False, label)
            return
        if res is None or res.fraction < 0.95:
            frac = getattr(res, "fraction", None)
            self.get_logger().warn(
                f"cartesian path incomplete ({label}): fraction={frac}")
            self._finish_step(False, label)
            return
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = res.solution
        f2 = self._exec_client.send_goal_async(goal)
        f2.add_done_callback(
            lambda f, lbl=label: self._on_exec_goal(f, lbl))

    def _on_exec_goal(self, future, label):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn(f"execute rejected: {label}")
            self._finish_step(False, label)
            return
        rf = handle.get_result_async()
        rf.add_done_callback(
            lambda f, lbl=label: self._on_exec_result(f, lbl))

    def _on_exec_result(self, future, label):
        try:
            code = future.result().result.error_code.val
            success = (code == MoveItErrorCodes.SUCCESS)
        except Exception as exc:
            self.get_logger().warn(f"execute result error ({label}): {exc}")
            success = False
        if not success:
            self.get_logger().warn(f"cartesian move failed ({label})")
        self._finish_step(success, label)

    def _make_move_goal(self, action):
        """构造 MoveGroup goal：panda_hand 原点移到 (x,y,z)，姿态手指向下。"""
        x, y, z = action["x"], action["y"], action["z"]
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = ARM_GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = self._planning_time
        req.max_velocity_scaling_factor = self._speed_scale
        req.max_acceleration_scaling_factor = self._speed_scale

        ws = WorkspaceParameters()
        ws.header.frame_id = WORLD_FRAME
        ws.min_corner = Vector3(x=-1.2, y=-1.2, z=0.0)
        ws.max_corner = Vector3(x=1.2, y=1.2, z=1.6)
        req.workspace_parameters = ws

        cons = Constraints()
        pc = PositionConstraint()
        pc.header = Header()
        pc.header.frame_id = WORLD_FRAME
        pc.link_name = HAND_LINK
        prim = SolidPrimitive()
        prim.type = SolidPrimitive.SPHERE
        prim.dimensions = [POS_TOL]
        pc.constraint_region.primitives.append(prim)
        pp = Pose()
        pp.position.x = float(x)
        pp.position.y = float(y)
        pp.position.z = float(z)
        pp.orientation.w = 1.0
        pc.constraint_region.primitive_poses.append(pp)
        pc.weight = 1.0
        cons.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header = Header()
        oc.header.frame_id = WORLD_FRAME
        oc.link_name = HAND_LINK
        oc.orientation = DOWN_QUAT
        oc.absolute_x_axis_tolerance = ORI_TOL
        oc.absolute_y_axis_tolerance = ORI_TOL
        oc.absolute_z_axis_tolerance = ORI_TOL
        oc.weight = 1.0
        cons.orientation_constraints.append(oc)

        req.goal_constraints.append(cons)
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        if action.get("keep_down"):
            # 夹持步规划时间加倍（带避障场景 diff 时规划更慢）
            req.allowed_planning_time = self._planning_time * 2.0
        if action.get("avoid_blocks"):
            # 色块/台面碰撞体已覆盖防扫防穿需求；不再加高度盒路径约束——
            # OMPL 简化后的路径会带回违约状态，被管线复检判 invalid（实测）
            goal.planning_options.planning_scene_diff = self._blocks_scene_diff()
        return goal

    def _blocks_scene_diff(self):
        """把世界模型中的色块作为临时碰撞体加入本次规划请求。

        世界模型 = 生成真值 + 自己放置的记录，不受腕部相机自遮挡影响；
        当前任务的目标块排除（否则会挡住自己的接近/下降路径）。
        """
        scene = PlanningScene()
        scene.is_diff = True
        for oid, (pos, side) in self._world.items():
            if oid == self._exclude_id:
                continue
            obj = CollisionObject()
            obj.header = Header()
            obj.header.frame_id = WORLD_FRAME
            obj.id = oid
            obj.operation = CollisionObject.ADD
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            s = max(0.03, side) + 0.01
            prim.dimensions = [s, s, s]
            pose = Pose()
            pose.position.x = float(pos.x)
            pose.position.y = float(pos.y)
            pose.position.z = float(pos.z)
            pose.orientation.w = 1.0
            obj.primitives.append(prim)
            obj.primitive_poses.append(pose)
            scene.world.collision_objects.append(obj)
        return scene

    # ---------- 动作完成回调 ----------
    def _on_move_goal(self, future, label):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().warn(f"move goal rejected: {label}")
            self._finish_step(False, label)
            return
        self._get_result = handle.get_result_async()
        self._get_result.add_done_callback(
            lambda f, lbl=label: self._on_move_result(f, lbl))

    def _on_move_result(self, future, label):
        try:
            result = future.result().result
            code = result.error_code.val
            success = (code == MoveItErrorCodes.SUCCESS)
        except Exception as exc:
            self.get_logger().warn(f"move result error {label}: {exc}")
            success = False
        if not success:
            self.get_logger().warn(f"move failed ({label}): code={code}")
        self._finish_step(success, label)

    def _finish_step(self, success, label):
        self._action_active = False
        if not success:
            # 失败时若还助搬着块：放回台面当前 xy，别让块悬空/跟随泄漏到下一任务
            self._drop_carry()
            self._state = TaskStatus.STATE_FAILED
            self.get_logger().error(
                f"task {self._current.task_id} FAILED at: {label}")
            self._publish_status(self._current, self._state, f"FAILED: {label}")
            self._current = None
            self._actions = []
            self._action_index = 0
            return
        self._publish_status(self._current, self._state, label)
        self._action_index += 1

    def _finish_task(self):
        # 记录放置位置进世界模型：后续任务的避障集合要知道这块在哪
        tid = self._current.target.object_id
        place = self._current.place_pose.pose.position
        self._world[tid] = (place, float(self._current.target.side_length_m))
        self._state = TaskStatus.STATE_SUCCESS
        self.get_logger().info(f"task {self._current.task_id} SUCCESS")
        self._publish_status(self._current, self._state, "done")
        self._current = None
        self._actions = []
        self._action_index = 0

    # ---------- 状态上报 ----------
    def _publish_status(self, task, state, message):
        status = TaskStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.task_id = task.task_id if task else 0
        status.state = state
        status.message = message
        status.elapsed_sec = float(self._elapsed)
        self._status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = MotionExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
