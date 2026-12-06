#!/usr/bin/env python3
"""把 vision 的带框检测图像话题（JPEG）落盘，用于离线判断误检。

vision 在 `publish_det_img:=true` 时会把「post-process 之后、与 brain 收到的一致」
的那批检测画在相机帧上，编码成 JPEG 发布到 /soccer/debug/detection_img。
本脚本只做「订阅 -> 写文件」：
  - 不依赖 cv2 / cv_bridge（data 本身就是 JPEG 字节，直接写 .jpg）；
  - 文件名用 header.stamp（与 /soccer/detection 同一相机帧时间戳），
    便于和 bag / ~/Workspace/vision_log/color_<stamp>.jpg 逐帧对齐。

用法（NX 上起完 vision 后另开一个终端，先 source 同一套 ROS 环境）：
  python3 det_dump.py                                   # 默认话题，写到 ~/det_debug
  python3 det_dump.py --out ~/det_debug --max 200        # 收 200 帧后退出
  python3 det_dump.py --topic /soccer/debug/detection_img/robot0
  python3 det_dump.py --timeout 10                       # 10 s 内无帧则报错退出

注意：vision 默认按 5 fps 发布（publish_det_img_fps），所以落盘不是全帧；
若 qos 报不匹配/一直无图，先 `ros2 topic hz` 确认发布端在发，再试 --reliable。
"""

import argparse
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


class DetDump(Node):
    def __init__(self, topic: str, out_dir: Path, max_files: int, reliable: bool):
        super().__init__("det_dump")
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.max_files = max_files
        self.saved = 0
        self.last_stamp = -1.0
        qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(CompressedImage, topic, self.callback, qos)
        self.get_logger().info(f"listening {topic} -> {self.out_dir}")

    def callback(self, msg: CompressedImage) -> None:
        if self.max_files and self.saved >= self.max_files:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 同一帧重复投递（DDS 重发/多发布者）时不重复写文件
        if abs(stamp - self.last_stamp) < 1e-6:
            return
        self.last_stamp = stamp
        name = f"det_{msg.header.stamp.sec:010d}_{msg.header.stamp.nanosec:09d}.jpg"
        path = self.out_dir / name
        try:
            path.write_bytes(bytes(msg.data))
        except OSError as exc:
            self.get_logger().error(f"write {path} failed: {exc}")
            return
        self.saved += 1
        if self.saved % 10 == 1:
            self.get_logger().info(f"{self.saved} frames, latest {name} ({len(msg.data)} B)")


def main() -> int:
    parser = argparse.ArgumentParser(description="Dump vision annotated detection frames to JPEG")
    parser.add_argument("--topic", default="/soccer/debug/detection_img",
                        help="debug detection image topic (add /<robot_name> suffix if configured)")
    parser.add_argument("--out", default="~/det_debug", help="output directory")
    parser.add_argument("--max", type=int, default=0, help="stop after N frames (0 = unlimited)")
    parser.add_argument("--reliable", action="store_true",
                        help="subscribe with RELIABLE QoS (default BEST_EFFORT, works with either publisher)")
    parser.add_argument("--timeout", type=float, default=0.0,
                        help="exit with error if no frame arrives within N seconds (0 = wait forever)")
    args = parser.parse_args()

    rclpy.init()
    node = DetDump(args.topic, Path(args.out).expanduser(), args.max, args.reliable)
    deadline = time.monotonic() + args.timeout if args.timeout > 0 else None

    # 单线程 spin_once + SIGINT -> KeyboardInterrupt，避免 executor.spin 的
    # ExternalShutdownException / traceback（Ctrl+C 收摊竞争）。
    signal.signal(signal.SIGINT, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if args.max and node.saved >= args.max:
                break
            if deadline is not None and time.monotonic() > deadline and node.saved == 0:
                node.get_logger().error("no frame received before timeout")
                node.destroy_node()
                rclpy.shutdown()
                return 1
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f"total {node.saved} frames -> {node.out_dir}")
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
