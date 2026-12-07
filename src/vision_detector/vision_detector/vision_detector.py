"""视觉感知节点：从腕部 RGBD 相机识别 5 个色块，输出 /vision/blocks。

处理流程：
1. 订阅 /sorting_camera/image_raw (RGB) 与 /sorting_camera/depth/image_raw
2. HSV 颜色阈值分割红/绿/蓝三类
3. 连通域提取，面积过滤掉工作台/分拣区的大色板
4. 用连通域内深度中位数 + 相机内参反投影到 camera_optical_frame
5. 经 TF 变换到 world，沿 world -z 减去半边长得到重心（与 scene 真值同定义）
6. 按颜色 + 相对尺寸分配 object_id，发布 BlockArray 到 /vision/blocks

注意：真值话题 /scene/blocks 只用于验收对照，本节点不订阅、不依赖。
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
import tf2_ros

from sorting_interfaces.msg import Block, BlockArray
from sorting_interfaces.srv import DetectBlocks

WORLD_FRAME = "world"
CAMERA_FRAME = "camera_optical_frame"

# HSV 阈值（Gazebo 纯色材质 + 软件渲染，实测稳定）
COLOR_RANGES = {
    Block.COLOR_RED:   ((0, 100, 70),   (10, 255, 255)),
    Block.COLOR_GREEN: ((35, 70, 55),   (85, 255, 255)),
    Block.COLOR_BLUE:  ((95, 70, 55),   (130, 255, 255)),
}

MIN_AREA = 40           # 小于此面积的视为噪点
MAX_AREA = 3000         # 大于此面积的视为工作台/分拣区色板
MIN_DEPTH = 0.10
MAX_DEPTH = 1.50


def quat_rotate(q, v):
    """四元数 q = [x,y,z,w] 旋转向量 v (numpy 3-vector)。"""
    x, y, z, w = q
    u = np.array([x, y, z])
    return v + 2.0 * w * np.cross(u, v) + 2.0 * np.cross(u, np.cross(u, v))


class VisionDetector(Node):
    def __init__(self):
        super().__init__("vision_detector")

        self._bridge = CvBridge()
        self._rgb = None
        self._depth = None
        self._depth_encoding = None
        self._K = None

        self._tfb = tf2_ros.Buffer()
        self._tfl = tf2_ros.TransformListener(self._tfb, self)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._pub = self.create_publisher(BlockArray, "/vision/blocks", qos)
        self._srv = self.create_service(
            DetectBlocks, "/vision/detect_blocks", self._on_detect)

        self.create_subscription(
            Image, "/sorting_camera/image_raw", self._cb_rgb, 10)
        self.create_subscription(
            Image, "/sorting_camera/depth/image_raw", self._cb_depth, 10)
        self.create_subscription(
            CameraInfo, "/sorting_camera/camera_info", self._cb_info, 10)

        self._timer = self.create_timer(1.0, self._detect_and_publish)
        self.get_logger().info("vision_detector ready")

    # ---------- 回调 ----------
    # 注意：rgb/depth 必须每帧更新。若只缓存第一帧，会锁定在相机启动瞬间
    # 的画面（彼时机械臂还在零位姿，视野里没有色块），检测将永远为 0。
    def _cb_rgb(self, msg):
        try:
            self._rgb = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as exc:
            self.get_logger().warn(f"rgb convert failed: {exc}")

    def _cb_depth(self, msg):
        try:
            self._depth = self._bridge.imgmsg_to_cv2(msg, "passthrough")
            self._depth_encoding = msg.encoding
        except Exception as exc:
            self.get_logger().warn(f"depth convert failed: {exc}")

    def _cb_info(self, msg):
        if self._K is None:
            self._K = np.array(msg.k, dtype=np.float64).reshape(3, 3)

    def _on_detect(self, request, response):
        del request
        blocks = self._detect()
        if blocks is not None:
            arr = BlockArray()
            arr.header = Header()
            arr.header.stamp = self.get_clock().now().to_msg()
            arr.header.frame_id = WORLD_FRAME
            arr.blocks = blocks
            arr.total_count = len(blocks)
            self._pub.publish(arr)
            response.blocks = arr
            response.success = True
        else:
            response.success = False
        return response

    # ---------- 主逻辑 ----------
    def _detect_and_publish(self):
        blocks = self._detect()
        if blocks is None:
            return
        arr = BlockArray()
        arr.header = Header()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.header.frame_id = WORLD_FRAME
        arr.blocks = blocks
        arr.total_count = len(blocks)
        self._pub.publish(arr)

    def _detect(self):
        if self._rgb is None or self._depth is None or self._K is None:
            return None

        # 取相机 -> world 变换
        try:
            t = self._tfb.lookup_transform(
                WORLD_FRAME, CAMERA_FRAME, rclpy.time.Time(),
                timeout=Duration(seconds=0.5))
        except Exception:
            return None
        tr = t.transform.translation
        cam_origin = np.array([tr.x, tr.y, tr.z])
        q = [t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w]

        # 深度统一为米
        depth = self._depth.astype(np.float32)
        if self._depth_encoding and "16U" in self._depth_encoding:
            depth = depth / 1000.0

        fx = self._K[0, 0]
        fy = self._K[1, 1]
        cx = self._K[0, 2]
        cy = self._K[1, 2]

        hsv = cv2.cvtColor(self._rgb, cv2.COLOR_BGR2HSV)
        raw = []   # dict(color, side_est, world_surface)

        for color, (lo, hi) in COLOR_RANGES.items():
            mask = cv2.inRange(hsv, np.array(lo), np.array(hi))
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < MIN_AREA or area > MAX_AREA:
                    continue

                # 连通域内深度中位数：只取 mask 内的像素，
                # 用整个 bounding box 会把周围底板的深度混进来（绿块曾因此偏 12cm）
                bx, by, bw, bh = cv2.boundingRect(cnt)
                local_mask = mask[by:by+bh, bx:bx+bw] > 0
                roi = depth[by:by+bh, bx:bx+bw]
                valid = roi[local_mask & np.isfinite(roi)
                            & (roi > MIN_DEPTH) & (roi < MAX_DEPTH)]
                if valid.size == 0:
                    continue
                # 深度取 70 分位（偏顶面）：高块的近侧侧脸会把中位数拉向相机，
                # 蓝大块曾因此 xy 偏 2.7cm；顶面质心的 xy 即块心 xy，
                # 配合下面的 z -= 半边长 得到块心
                dep = float(np.percentile(valid, 70))
                if not (MIN_DEPTH < dep < MAX_DEPTH):
                    continue

                # 连通域质心作为像素中心
                M = cv2.moments(cnt)
                if M["m00"] == 0:
                    continue
                u = M["m10"] / M["m00"]
                v = M["m01"] / M["m00"]

                # 反投影到相机系，再变换到 world
                p_cam = np.array([(u - cx) / fx * dep,
                                  (v - cy) / fy * dep,
                                  dep])
                p_world = cam_origin + quat_rotate(q, p_cam)

                # 侧长估计（面积法，抗倾斜噪声优于包围盒宽度）
                side_est = math.sqrt(area) * dep / fx
                raw.append({"color": color,
                            "side": side_est,
                            "world": p_world})

        if not raw:
            return None

        # 按颜色分组，分配 object_id 与尺寸类别
        by_color = {}
        for item in raw:
            by_color.setdefault(item["color"], []).append(item)

        blocks = []
        for color, items in by_color.items():
            if color == Block.COLOR_RED:
                if len(items) < 1:
                    continue
                blocks.append(self._make_block(items[0], "block_red_1",
                                               Block.SIZE_STANDARD, 0.05))
            elif color == Block.COLOR_GREEN:
                # 与 scene_manager 的 BLOCK_SPECS 保持一致：
                # green_1 在 x=-0.36，green_2 在 x=-0.43，即按 x 降序编号
                if len(items) < 2:
                    continue
                items.sort(key=lambda it: it["world"][0], reverse=True)
                for i, it in enumerate(items):
                    blocks.append(self._make_block(it, f"block_green_{i+1}",
                                                   Block.SIZE_STANDARD, 0.05))
            elif color == Block.COLOR_BLUE:
                # 任务书：蓝色两块一大一小，大块在下、小块在上
                if len(items) < 2:
                    continue
                items.sort(key=lambda it: it["side"], reverse=True)
                large, small = items[0], items[1]
                blocks.append(self._make_block(large, "block_blue_large",
                                               Block.SIZE_LARGE, 0.07))
                blocks.append(self._make_block(small, "block_blue_small",
                                               Block.SIZE_SMALL, 0.04))

        return blocks

    @staticmethod
    def _make_block(item, object_id, size_class, nominal_side):
        """生成 Block：world 坐标取重心（表面点沿 world -z 减半边长）。"""
        block = Block()
        block.header = Header()
        block.header.frame_id = WORLD_FRAME
        block.object_id = object_id
        block.color = item["color"]
        block.size_class = size_class
        block.side_length_m = nominal_side
        block.confidence = 0.95

        p = item["world"]
        pose = PoseStamped()
        pose.header = block.header
        pose.pose.position.x = float(p[0])
        pose.pose.position.y = float(p[1])
        pose.pose.position.z = float(p[2] - nominal_side / 2.0)
        pose.pose.orientation.w = 1.0
        block.pose = pose
        return block


def main(args=None):
    rclpy.init(args=args)
    node = VisionDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
