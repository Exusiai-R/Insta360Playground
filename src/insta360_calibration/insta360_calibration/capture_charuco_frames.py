import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from .common import charuco_coverage, create_charuco_board, detect_charuco, draw_detection, save_json, split_dual_fisheye


class CaptureCharucoFrames(Node):
    def __init__(self, args):
        super().__init__("capture_charuco_frames")
        self.args = args
        self.bridge = CvBridge()
        self.output_dir = Path(args.output_dir)
        self.raw_dir = self.output_dir / "raw"
        self.front_dir = self.output_dir / "front"
        self.back_dir = self.output_dir / "back"
        self.overlay_dir = self.output_dir / "overlay"
        for directory in [self.raw_dir, self.front_dir, self.back_dir, self.overlay_dir]:
            directory.mkdir(parents=True, exist_ok=True)

        self.board = create_charuco_board(
            args.squares_x,
            args.squares_y,
            args.square_length,
            args.marker_length,
            args.dictionary,
        )
        self.dictionary = self.board.dictionary
        self.count = 0
        self.last_save_time = 0.0
        self.window_name = "Insta360 Charuco Calibration"
        self.preview_enabled = bool(args.preview)
        self.received_images = 0
        self.latest_preview = None
        self.latest_payload = None
        self.metadata = {
            "topic": args.topic,
            "crop_size": args.crop_size,
            "squares_x": args.squares_x,
            "squares_y": args.squares_y,
            "square_length": args.square_length,
            "marker_length": args.marker_length,
            "dictionary": args.dictionary,
            "frames": [],
        }

        qos = QoSProfile(depth=args.qos_depth)
        if args.qos == "best_effort":
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        else:
            qos.reliability = ReliabilityPolicy.RELIABLE
        self.subscription = self.create_subscription(Image, args.topic, self.image_callback, qos)
        self.get_logger().info(f"Saving Charuco frames to {self.output_dir}")
        self.get_logger().info(f"Need {args.max_frames} frames; min corners per lens={args.min_corners}")
        self.get_logger().info(f"Subscribing to {args.topic} with qos={args.qos}, depth={args.qos_depth}")
        if self.preview_enabled:
            cv2.namedWindow(self.window_name, cv2.WINDOW_NORMAL)
            self.preview_timer = self.create_timer(0.05, self.preview_tick)
            self.get_logger().info("Preview enabled: press 's' to save current frame, 'q' to quit")

    def image_callback(self, msg):
        now = time.monotonic()
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            front, back = split_dual_fisheye(image, self.args.crop_size)
        except Exception as exc:
            self.get_logger().warning(f"failed to process image: {exc}")
            return
        self.received_images += 1
        if self.received_images == 1:
            self.get_logger().info(
                f"first image received: raw={image.shape[1]}x{image.shape[0]} "
                f"front={front.shape[1]}x{front.shape[0]} back={back.shape[1]}x{back.shape[0]}"
            )

        front_detection = detect_charuco(front, self.board, self.dictionary)
        back_detection = detect_charuco(back, self.board, self.dictionary)
        front_quality = charuco_coverage(front.shape, front_detection)
        back_quality = charuco_coverage(back.shape, back_detection)
        front_count = front_quality["count"]
        back_count = back_quality["count"]

        front_overlay = draw_detection(front, front_detection)
        back_overlay = draw_detection(back, back_detection)
        overlay = cv2.hconcat([back_overlay, front_overlay])
        self.draw_status(overlay, front_quality, back_quality)
        if self.preview_enabled:
            self.latest_preview = overlay
            self.latest_payload = (image, front, back, overlay, front_quality, back_quality, now)

        if self.count >= self.args.max_frames:
            return

        has_enough_corners = max(front_count, back_count) >= self.args.min_corners
        auto_save = has_enough_corners and (now - self.last_save_time >= self.args.interval)
        if not auto_save:
            return

        self.save_frame(image, front, back, overlay, front_quality, back_quality, now, False)

        if self.count >= self.args.max_frames:
            self.get_logger().info("capture complete; press Ctrl-C to exit")

    def preview_tick(self):
        if not self.preview_enabled:
            return
        if self.latest_preview is None:
            preview = np.zeros((520, 960, 3), dtype=np.uint8)
            lines = [
                "Waiting for /dual_fisheye/image ...",
                f"topic: {self.args.topic}",
                f"qos: {self.args.qos}, depth: {self.args.qos_depth}",
                "If this window stays blank, check: ros2 topic hz /dual_fisheye/image",
                "q/esc: quit",
            ]
            y = 80
            for line in lines:
                cv2.putText(preview, line, (32, y), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (40, 255, 80), 2, cv2.LINE_AA)
                y += 42
        else:
            preview = self.latest_preview
            if self.args.preview_width > 0 and preview.shape[1] > self.args.preview_width:
                scale = self.args.preview_width / preview.shape[1]
                preview = cv2.resize(preview, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)

        cv2.imshow(self.window_name, preview)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q") or key == 27:
            self.get_logger().info("preview quit requested")
            rclpy.shutdown()
            return
        if key == ord("s"):
            if self.latest_payload is None:
                self.get_logger().warning("manual save ignored: no image received yet")
                return
            image, front, back, overlay, front_quality, back_quality, now = self.latest_payload
            if max(front_quality["count"], back_quality["count"]) < 4:
                self.get_logger().warning("manual save ignored: no usable Charuco detection")
                return
            if self.count < self.args.max_frames:
                self.save_frame(image, front, back, overlay, front_quality, back_quality, now, True)

    def draw_status(self, overlay, front_quality, back_quality):
        lines = [
            f"saved {self.count}/{self.args.max_frames}  interval {self.args.interval:.2f}s",
            f"back  corners={back_quality['count']} cov={back_quality['coverage']:.3f} edge={back_quality['edge_coverage']:.2f}",
            f"front corners={front_quality['count']} cov={front_quality['coverage']:.3f} edge={front_quality['edge_coverage']:.2f}",
            "s: save current  q/esc: quit",
        ]
        y = 28
        for line in lines:
            cv2.putText(overlay, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(overlay, line, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (40, 255, 80), 2, cv2.LINE_AA)
            y += 32

    def save_frame(self, image, front, back, overlay, front_quality, back_quality, now, manual_save):
        front_count = front_quality["count"]
        back_count = back_quality["count"]
        stamp = f"{self.count:05d}"
        raw_path = self.raw_dir / f"{stamp}.png"
        front_path = self.front_dir / f"{stamp}.png"
        back_path = self.back_dir / f"{stamp}.png"
        overlay_path = self.overlay_dir / f"{stamp}.png"
        cv2.imwrite(str(raw_path), image)
        cv2.imwrite(str(front_path), front)
        cv2.imwrite(str(back_path), back)
        cv2.imwrite(str(overlay_path), overlay)

        self.metadata["frames"].append({
            "index": self.count,
            "manual_save": manual_save,
            "raw": str(raw_path),
            "front": str(front_path),
            "back": str(back_path),
            "overlay": str(overlay_path),
            "front_corners": front_count,
            "back_corners": back_count,
            "front_coverage": front_quality["coverage"],
            "back_coverage": back_quality["coverage"],
            "front_edge_coverage": front_quality["edge_coverage"],
            "back_edge_coverage": back_quality["edge_coverage"],
        })
        save_json(self.output_dir / "metadata.json", self.metadata)
        self.count += 1
        self.last_save_time = now
        self.get_logger().info(
            f"saved frame {self.count}/{self.args.max_frames}: "
            f"front={front_count} cov={front_quality['coverage']:.3f} edge={front_quality['edge_coverage']:.2f} "
            f"back={back_count} cov={back_quality['coverage']:.3f} edge={back_quality['edge_coverage']:.2f}"
        )


def main():
    parser = argparse.ArgumentParser(description="Capture split dual-fisheye Charuco calibration frames from ROS images.")
    parser.add_argument("--topic", default="/dual_fisheye/image")
    parser.add_argument("--qos", choices=["best_effort", "reliable"], default="best_effort")
    parser.add_argument("--qos-depth", type=int, default=5)
    parser.add_argument("--output-dir", default="calib_data")
    parser.add_argument("--max-frames", type=int, default=80)
    parser.add_argument("--interval", type=float, default=0.5)
    parser.add_argument("--crop-size", type=int, default=0)
    parser.add_argument("--min-corners", type=int, default=8)
    parser.add_argument("--squares-x", type=int, default=7)
    parser.add_argument("--squares-y", type=int, default=10)
    parser.add_argument("--square-length", type=float, required=True)
    parser.add_argument("--marker-length", type=float, required=True)
    parser.add_argument("--dictionary", default="DICT_5X5_100")
    parser.add_argument("--preview", action="store_true", help="Show an OpenCV preview window with Charuco detections.")
    parser.add_argument("--preview-width", type=int, default=1600, help="Resize preview window image to this width; <=0 disables resize.")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = CaptureCharucoFrames(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        save_json(Path(args.output_dir) / "metadata.json", node.metadata)
        if getattr(node, "preview_enabled", False):
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
