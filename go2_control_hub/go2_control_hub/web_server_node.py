#!/usr/bin/env python3
import json
import threading
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image, CompressedImage
from unitree_go.msg import SportModeState, LidarState, BmsState

import numpy as np
import cv2
from flask import Flask, send_from_directory, Response, request, jsonify

try:
    from ament_index_python.packages import get_package_share_directory
    SHARE_DIR = get_package_share_directory('go2_control_hub')
except Exception:
    SHARE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class WebServerNode(Node):
    def __init__(self):
        super().__init__('web_server_node')

        self.declare_parameter('port', 8080)
        self.declare_parameter('stream_fps', 10)
        self.declare_parameter('jpeg_quality', 50)
        self.port = int(self.get_parameter('port').value)
        self.stream_fps = int(self.get_parameter('stream_fps').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        # Latest JPEG bytes storage (already compressed)
        self.realsense_color_jpeg = None
        self.realsense_depth_jpeg = None
        self.front_camera_jpeg = None
        self.robot_state = {}
        self.lidar_state = {}
        self.bms_state = {}
        self.position_history = deque(maxlen=2000)
        self._lock = threading.Lock()

        # Subscribe to compressed topics (pre-encoded JPEG - no re-encoding needed)
        self.create_subscription(
            CompressedImage, '/realsense/color/compressed', self._rs_color_compressed_cb, 1)
        self.create_subscription(
            CompressedImage, '/realsense/depth/compressed', self._rs_depth_compressed_cb, 1)
        self.create_subscription(
            CompressedImage, '/go2/front_camera/compressed', self._front_compressed_cb, 1)

        # Fallback: subscribe to raw topics in case compressed not available
        self.create_subscription(
            Image, '/realsense/color/image_raw', self._rs_color_cb, 1)
        self.create_subscription(
            Image, '/realsense/depth/image_raw', self._rs_depth_cb, 1)
        self.create_subscription(
            Image, '/go2/front_camera/image_raw', self._front_camera_cb, 1)

        # State subscriptions
        self.create_subscription(
            String, '/go2/robot_state_json', self._robot_state_cb, 10)
        self.create_subscription(
            SportModeState, 'lf/sportmodestate', self._sport_state_cb, 10)
        self.create_subscription(
            LidarState, 'utlidar/lidar_state', self._lidar_state_cb, 10)
        self.create_subscription(
            BmsState, 'bms/state', self._bms_state_cb, 10)

        # Track whether we're getting compressed data (prefer over raw)
        self._has_compressed_rs_color = False
        self._has_compressed_rs_depth = False
        self._has_compressed_front = False

        # Command publisher
        self.cmd_pub = self.create_publisher(String, '/go2/command', 10)

        # Flask app
        self.app = Flask(__name__, static_folder=None)
        self._setup_routes()

        self.flask_thread = threading.Thread(target=self._run_flask, daemon=True)
        self.flask_thread.start()
        self.get_logger().info(
            f'Web server started on http://0.0.0.0:{self.port} '
            f'(stream {self.stream_fps}fps, q={self.jpeg_quality})')

    # ---- Compressed callbacks (preferred, zero re-encoding) ----
    def _rs_color_compressed_cb(self, msg):
        with self._lock:
            self.realsense_color_jpeg = bytes(msg.data)
            self._has_compressed_rs_color = True

    def _rs_depth_compressed_cb(self, msg):
        with self._lock:
            self.realsense_depth_jpeg = bytes(msg.data)
            self._has_compressed_rs_depth = True

    def _front_compressed_cb(self, msg):
        with self._lock:
            self.front_camera_jpeg = bytes(msg.data)
            self._has_compressed_front = True

    # ---- Raw callbacks (fallback if compressed not available) ----
    def _rs_color_cb(self, msg):
        if self._has_compressed_rs_color:
            return
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            _, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            with self._lock:
                self.realsense_color_jpeg = jpeg.tobytes()
        except Exception:
            pass

    def _rs_depth_cb(self, msg):
        if self._has_compressed_rs_depth:
            return
        try:
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            depth_norm = cv2.normalize(depth, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            depth_color = cv2.applyColorMap(depth_norm, cv2.COLORMAP_JET)
            _, jpeg = cv2.imencode('.jpg', depth_color, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            with self._lock:
                self.realsense_depth_jpeg = jpeg.tobytes()
        except Exception:
            pass

    def _front_camera_cb(self, msg):
        if self._has_compressed_front:
            return
        try:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            _, jpeg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
            with self._lock:
                self.front_camera_jpeg = jpeg.tobytes()
        except Exception:
            pass

    # ---- State callbacks ----
    def _robot_state_cb(self, msg):
        try:
            with self._lock:
                self.robot_state = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _sport_state_cb(self, msg):
        with self._lock:
            pos = [round(float(v), 4) for v in msg.position]
            self.robot_state = {
                'mode': int(msg.mode),
                'progress': float(msg.progress),
                'gait_type': int(msg.gait_type),
                'body_height': float(msg.body_height),
                'foot_raise_height': float(msg.foot_raise_height),
                'position': pos,
                'velocity': [round(float(v), 4) for v in msg.velocity],
                'yaw_speed': round(float(msg.yaw_speed), 4),
                'imu': {
                    'rpy': [round(float(v), 4) for v in msg.imu_state.rpy],
                    'gyroscope': [round(float(v), 4) for v in msg.imu_state.gyroscope],
                    'accelerometer': [round(float(v), 4) for v in msg.imu_state.accelerometer],
                    'temperature': int(msg.imu_state.temperature),
                },
                'foot_force': [int(v) for v in msg.foot_force],
                'range_obstacle': [round(float(v), 4) for v in msg.range_obstacle],
                'error_code': int(msg.error_code),
            }
            self.position_history.append({
                'x': pos[0], 'y': pos[1], 'z': pos[2],
                'yaw': round(float(msg.imu_state.rpy[2]), 4),
            })

    def _lidar_state_cb(self, msg):
        with self._lock:
            self.lidar_state = {
                'firmware_version': msg.firmware_version,
                'rotation_speed': round(float(msg.sys_rotation_speed), 2),
                'cloud_frequency': round(float(msg.cloud_frequency), 2),
                'cloud_size': int(msg.cloud_size),
                'cloud_packet_loss': round(float(msg.cloud_packet_loss_rate), 4),
                'imu_frequency': round(float(msg.imu_frequency), 2),
                'imu_rpy': [round(float(v), 4) for v in msg.imu_rpy],
                'error_state': int(msg.error_state),
            }

    def _bms_state_cb(self, msg):
        with self._lock:
            self.bms_state = {
                'soc': int(msg.soc),
                'current': int(msg.current),
                'cycle': int(msg.cycle),
                'status': int(msg.status),
                'cell_voltages': [int(v) for v in msg.cell_vol],
            }

    # ---- Flask routes ----
    def _setup_routes(self):
        @self.app.route('/')
        def index():
            static_dir = os.path.join(SHARE_DIR, 'static')
            return send_from_directory(static_dir, 'index.html')

        @self.app.route('/api/state')
        def get_state():
            with self._lock:
                return jsonify({
                    'robot': self.robot_state,
                    'lidar': self.lidar_state,
                    'bms': self.bms_state,
                })

        @self.app.route('/api/position_history')
        def get_position_history():
            with self._lock:
                return jsonify(list(self.position_history))

        @self.app.route('/api/command', methods=['POST'])
        def send_command():
            data = request.get_json()
            if not data:
                return jsonify({'error': 'No JSON body'}), 400
            msg = String()
            msg.data = json.dumps(data)
            self.cmd_pub.publish(msg)
            self.get_logger().info(f'Web command: {data.get("action", "unknown")}')
            return jsonify({'status': 'ok'})

        # Snapshot endpoints (single JPEG frame - for polling mode)
        @self.app.route('/snapshot/realsense_color')
        def rs_color_snapshot():
            return self._get_snapshot('color')

        @self.app.route('/snapshot/realsense_depth')
        def rs_depth_snapshot():
            return self._get_snapshot('depth')

        @self.app.route('/snapshot/front_camera')
        def front_snapshot():
            return self._get_snapshot('front')

        # MJPEG streams (kept for compatibility but at lower fps)
        @self.app.route('/stream/realsense_color')
        def rs_color_stream():
            return Response(
                self._generate_mjpeg('color'),
                mimetype='multipart/x-mixed-replace; boundary=frame')

        @self.app.route('/stream/realsense_depth')
        def rs_depth_stream():
            return Response(
                self._generate_mjpeg('depth'),
                mimetype='multipart/x-mixed-replace; boundary=frame')

        @self.app.route('/stream/front_camera')
        def front_camera_stream():
            return Response(
                self._generate_mjpeg('front'),
                mimetype='multipart/x-mixed-replace; boundary=frame')

    def _get_snapshot(self, stream_type):
        with self._lock:
            if stream_type == 'color':
                frame = self.realsense_color_jpeg
            elif stream_type == 'depth':
                frame = self.realsense_depth_jpeg
            elif stream_type == 'front':
                frame = self.front_camera_jpeg
            else:
                frame = None

        if frame:
            return Response(frame, mimetype='image/jpeg',
                          headers={'Cache-Control': 'no-cache, no-store'})
        else:
            # 1x1 transparent pixel as placeholder
            return Response(b'', status=204)

    def _generate_mjpeg(self, stream_type):
        interval = 1.0 / self.stream_fps
        while True:
            with self._lock:
                if stream_type == 'color':
                    frame = self.realsense_color_jpeg
                elif stream_type == 'depth':
                    frame = self.realsense_depth_jpeg
                elif stream_type == 'front':
                    frame = self.front_camera_jpeg
                else:
                    frame = None

            if frame:
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
            else:
                # Small "No Signal" placeholder
                placeholder = np.zeros((120, 160, 3), dtype=np.uint8)
                cv2.putText(placeholder, 'No Signal', (20, 65),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
                _, jpeg = cv2.imencode('.jpg', placeholder,
                                       [cv2.IMWRITE_JPEG_QUALITY, 30])
                yield (b'--frame\r\n'
                       b'Content-Type: image/jpeg\r\n\r\n' + jpeg.tobytes() + b'\r\n')
            time.sleep(interval)

    def _run_flask(self):
        self.app.run(host='0.0.0.0', port=self.port, threaded=True)


def main(args=None):
    rclpy.init(args=args)
    node = WebServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
