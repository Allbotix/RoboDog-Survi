#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
import numpy as np

try:
    import pyrealsense2 as rs
    HAS_REALSENSE = True
except ImportError:
    HAS_REALSENSE = False

try:
    import cv2
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False


class RealSenseNode(Node):
    def __init__(self):
        super().__init__('realsense_node')

        self.declare_parameter('camera_name', 'realsense')
        self.declare_parameter('width', 424)
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 15)
        self.declare_parameter('enable_depth', True)
        self.declare_parameter('enable_color', True)
        self.declare_parameter('jpeg_quality', 50)

        self.camera_name = str(self.get_parameter('camera_name').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = int(self.get_parameter('fps').value)
        self.enable_depth = bool(self.get_parameter('enable_depth').value)
        self.enable_color = bool(self.get_parameter('enable_color').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        prefix = f'/{self.camera_name}'
        self.color_pub = self.create_publisher(Image, f'{prefix}/color/image_raw', 1)
        self.depth_pub = self.create_publisher(Image, f'{prefix}/depth/image_raw', 1)
        self.color_compressed_pub = self.create_publisher(
            CompressedImage, f'{prefix}/color/compressed', 1)
        self.depth_compressed_pub = self.create_publisher(
            CompressedImage, f'{prefix}/depth/compressed', 1)

        if not HAS_REALSENSE:
            self.get_logger().error('pyrealsense2 not installed. Cannot start RealSense.')
            return

        if not HAS_CV2:
            self.get_logger().error('cv2 not installed. Cannot compress images.')
            return

        self.pipeline = None
        self.align = None
        self._init_camera()

        if self.pipeline is None:
            return

        # Allow camera to warm up before starting capture timer
        import time
        time.sleep(1.0)
        self.timer = self.create_timer(1.0 / self.fps, self._capture_callback)
        self.get_logger().info(
            f'RealSense node started: {self.camera_name} '
            f'({self.width}x{self.height}@{self.fps}fps, q={self.jpeg_quality})'
        )

    def _init_camera(self):
        try:
            self.pipeline = rs.pipeline()
            config = rs.config()

            ctx = rs.context()
            devices = ctx.query_devices()
            serial = None
            for dev in devices:
                dev_name = dev.get_info(rs.camera_info.name)
                self.get_logger().info(f'Found device: {dev_name}')
                if 'RealSense' in dev_name or self.camera_name.lower() in dev_name.lower():
                    serial = dev.get_info(rs.camera_info.serial_number)
                    self.get_logger().info(f'Using device serial: {serial}')
                    break

            if serial:
                config.enable_device(serial)

            if self.enable_color:
                config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
            if self.enable_depth:
                config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)

            self.pipeline.start(config)
            self.align = rs.align(rs.stream.color)
            self.get_logger().info('RealSense pipeline started successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize RealSense: {e}')
            self.pipeline = None

    def _capture_callback(self):
        if self.pipeline is None:
            return

        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=5000)
            aligned = self.align.process(frames)
            now = self.get_clock().now().to_msg()
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]

            if self.enable_color:
                color_frame = aligned.get_color_frame()
                if color_frame:
                    color_image = np.asanyarray(color_frame.get_data())

                    # Raw image
                    msg = Image()
                    msg.header.stamp = now
                    msg.header.frame_id = f'{self.camera_name}_color_optical_frame'
                    msg.height = color_image.shape[0]
                    msg.width = color_image.shape[1]
                    msg.encoding = 'bgr8'
                    msg.is_bigendian = False
                    msg.step = color_image.shape[1] * 3
                    msg.data = color_image.tobytes()
                    self.color_pub.publish(msg)

                    # Compressed JPEG
                    _, jpeg = cv2.imencode('.jpg', color_image, encode_params)
                    comp = CompressedImage()
                    comp.header.stamp = now
                    comp.header.frame_id = f'{self.camera_name}_color_optical_frame'
                    comp.format = 'jpeg'
                    comp.data = jpeg.tobytes()
                    self.color_compressed_pub.publish(comp)

            if self.enable_depth:
                depth_frame = aligned.get_depth_frame()
                if depth_frame:
                    depth_image = np.asanyarray(depth_frame.get_data())

                    # Raw depth
                    msg = Image()
                    msg.header.stamp = now
                    msg.header.frame_id = f'{self.camera_name}_depth_optical_frame'
                    msg.height = depth_image.shape[0]
                    msg.width = depth_image.shape[1]
                    msg.encoding = '16UC1'
                    msg.is_bigendian = False
                    msg.step = depth_image.shape[1] * 2
                    msg.data = depth_image.tobytes()
                    self.depth_pub.publish(msg)

                    # Compressed depth (colorized JET)
                    depth_norm = cv2.normalize(depth_image, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
                    depth_color = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
                    _, jpeg = cv2.imencode('.jpg', depth_color, encode_params)
                    comp = CompressedImage()
                    comp.header.stamp = now
                    comp.header.frame_id = f'{self.camera_name}_depth_optical_frame'
                    comp.format = 'jpeg'
                    comp.data = jpeg.tobytes()
                    self.depth_compressed_pub.publish(comp)

        except Exception as e:
            self.get_logger().warn(f'Frame capture error: {e}')

    def destroy_node(self):
        if self.pipeline:
            try:
                self.pipeline.stop()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RealSenseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
