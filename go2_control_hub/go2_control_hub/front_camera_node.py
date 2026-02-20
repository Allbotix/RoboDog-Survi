#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
import numpy as np
import cv2
import subprocess


class FrontCameraNode(Node):
    def __init__(self):
        super().__init__('front_camera_node')

        self.declare_parameter('device_index', -1)  # -1 = auto-detect (skip RealSense)
        self.declare_parameter('width', 320)
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 15)
        self.declare_parameter('jpeg_quality', 50)

        self.device_index = int(self.get_parameter('device_index').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = int(self.get_parameter('fps').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        self.image_pub = self.create_publisher(Image, '/go2/front_camera/image_raw', 1)
        self.compressed_pub = self.create_publisher(
            CompressedImage, '/go2/front_camera/compressed', 1)

        self.cap = None
        self._realsense_devices = self._get_realsense_video_devices()
        self._init_camera()

        if self.cap and self.cap.isOpened():
            self.timer = self.create_timer(1.0 / self.fps, self._capture_callback)
            self.get_logger().info(
                f'Front camera started: /dev/video{self.device_index} '
                f'({self.width}x{self.height}@{self.fps}fps, q={self.jpeg_quality})')
        else:
            self.get_logger().warn(
                'No non-RealSense camera found. Front camera node idle. '
                'RealSense owns /dev/video0-5. Connect a separate USB camera for front cam.')

    def _get_realsense_video_devices(self):
        """Find which /dev/videoN devices belong to RealSense so we skip them."""
        rs_devices = set()
        try:
            result = subprocess.run(
                ['v4l2-ctl', '--list-devices'],
                capture_output=True, text=True, timeout=5)
            lines = result.stdout.split('\n')
            is_realsense = False
            for line in lines:
                if 'RealSense' in line:
                    is_realsense = True
                elif line.strip() == '':
                    is_realsense = False
                elif is_realsense and '/dev/video' in line:
                    try:
                        idx = int(line.strip().replace('/dev/video', ''))
                        rs_devices.add(idx)
                    except ValueError:
                        pass
            self.get_logger().info(f'RealSense V4L2 devices (will skip): {rs_devices}')
        except Exception as e:
            self.get_logger().warn(f'Could not list V4L2 devices: {e}')
        return rs_devices

    def _init_camera(self):
        # If user specified a device index explicitly, try it
        if self.device_index >= 0:
            if self.device_index in self._realsense_devices:
                self.get_logger().warn(
                    f'/dev/video{self.device_index} is a RealSense device! Skipping to avoid conflict.')
            else:
                cap = cv2.VideoCapture(self.device_index)
                if cap.isOpened():
                    ret, _ = cap.read()
                    if ret:
                        self.cap = cap
                        self._configure_cap()
                        return
                    cap.release()

        # Auto-detect: scan video devices, skip RealSense ones
        for idx in range(10):
            if idx in self._realsense_devices:
                continue
            cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                ret, _ = cap.read()
                if ret:
                    self.cap = cap
                    self.device_index = idx
                    self._configure_cap()
                    self.get_logger().info(f'Auto-detected front camera at /dev/video{idx}')
                    return
                cap.release()

    def _configure_cap(self):
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    def _capture_callback(self):
        if not self.cap or not self.cap.isOpened():
            return

        # Drain buffer to get the latest frame
        for _ in range(3):
            self.cap.grab()
        ret, frame = self.cap.retrieve()
        if not ret:
            ret, frame = self.cap.read()
        if not ret:
            return

        now = self.get_clock().now().to_msg()

        # Publish compressed JPEG (primary - used by web server)
        _, jpeg = cv2.imencode('.jpg', frame,
                               [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        comp_msg = CompressedImage()
        comp_msg.header.stamp = now
        comp_msg.header.frame_id = 'go2_front_camera'
        comp_msg.format = 'jpeg'
        comp_msg.data = jpeg.tobytes()
        self.compressed_pub.publish(comp_msg)

        # Publish raw image too (for ROS2 tools like rviz)
        msg = Image()
        msg.header.stamp = now
        msg.header.frame_id = 'go2_front_camera'
        msg.height = frame.shape[0]
        msg.width = frame.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = frame.shape[1] * 3
        msg.data = frame.tobytes()
        self.image_pub.publish(msg)

    def destroy_node(self):
        if self.cap:
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FrontCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
