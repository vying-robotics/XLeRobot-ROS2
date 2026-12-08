#!/usr/bin/env python3
"""Publish robot's three USB cameras (head, left wrist, right wrist) as JPEG for Foxglove.

Topics /cams/<name>/image/compressed (sensor_msgs/CompressedImage),
640 x 480 at FPS frames per second each (~1-2 MB/s for all three over Wi-Fi).
For driving and mapping only: it opens the cameras, which LeRobot needs to itself,
so don't run it during demo recording, policy trials, or the skill runner.

    ros2 run xlerobot_ui usb_cams.py --ros-args -p fps:=10.0
    ros2 run xlerobot_ui usb_cams.py --ros-args -p right_wrist_device:=/dev/video5   # camera off its udev port
"""
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

CAMERAS = {"head": "/dev/cam_head", "left_wrist": "/dev/cam_left_wrist", "right_wrist": "/dev/cam_right_wrist"}


class UsbCams(Node):
    def __init__(self):
        super().__init__("usb_cams")
        self.fps = float(self.declare_parameter("fps", 10.0).value)
        self.quality = int(self.declare_parameter("jpeg_quality", 70).value)
        self.running = True
        devices = {name: self.declare_parameter(f"{name}_device", dev).value for name, dev in CAMERAS.items()}
        self.threads = [threading.Thread(target=self.stream, args=(name, dev), daemon=True)
                        for name, dev in devices.items()]
        for t in self.threads:
            t.start()

    def stream(self, name: str, dev: str) -> None:
        pub = self.create_publisher(CompressedImage, f"cams/{name}/image/compressed", 1)
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 30)
        if not cap.isOpened():
            self.get_logger().error(f"{name}: can't open {dev} (in use by LeRobot?)")
            return
        period, last = 1.0 / self.fps, 0.0
        while self.running and rclpy.ok():
            ok, frame = cap.read()                     # read every frame: keeps driver buffer fresh
            if not ok:
                time.sleep(0.05)
                continue
            now = time.monotonic()
            if now - last < period:
                continue
            last = now
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                msg = CompressedImage(format="jpeg", data=jpg.tobytes())
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = f"{name}_camera"
                pub.publish(msg)
        cap.release()


def main() -> None:
    rclpy.init()
    node = UsbCams()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        time.sleep(0.3)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
