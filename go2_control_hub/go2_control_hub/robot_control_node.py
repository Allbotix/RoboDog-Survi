#!/usr/bin/env python3
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from unitree_api.msg import Request, RequestHeader, RequestIdentity, RequestLease, RequestPolicy
from unitree_go.msg import SportModeState

# Sport API IDs
API_ID = {
    'damp': 1001,
    'balance_stand': 1002,
    'stop_move': 1003,
    'stand_up': 1004,
    'stand_down': 1005,
    'recovery_stand': 1006,
    'euler': 1007,
    'move': 1008,
    'sit': 1009,
    'rise_sit': 1010,
    'speed_level': 1015,
    'hello': 1016,
    'stretch': 1017,
    'content': 1020,
    'dance1': 1022,
    'dance2': 1023,
    'switch_joystick': 1027,
    'pose': 1028,
    'scrape': 1029,
    'front_flip': 1030,
    'front_jump': 1031,
    'front_pounce': 1032,
    'heart': 1036,
    'static_walk': 1061,
    'trot_run': 1062,
    'economic_gait': 1063,
    'left_flip': 2041,
    'back_flip': 2043,
    'handstand': 2044,
    'free_walk': 2045,
    'free_bound': 2046,
    'free_jump': 2047,
    'free_avoid': 2048,
    'classic_walk': 2049,
    'walk_upright': 2050,
    'cross_step': 2051,
}


class RobotControlNode(Node):
    def __init__(self):
        super().__init__('robot_control_node')

        self.sport_pub = self.create_publisher(Request, '/api/sport/request', 10)
        self.state_pub = self.create_publisher(String, '/go2/robot_state_json', 10)

        self.cmd_sub = self.create_subscription(
            String, '/go2/command', self._command_callback, 10)

        self.state_sub = self.create_subscription(
            SportModeState, 'lf/sportmodestate', self._state_callback, 10)

        self.latest_state = {}
        self.get_logger().info('Robot control node started')

    def _build_request(self, api_id, parameter=''):
        req = Request()
        req.header = RequestHeader()
        req.header.identity = RequestIdentity()
        req.header.identity.id = 0
        req.header.identity.api_id = api_id
        req.header.lease = RequestLease()
        req.header.lease.id = 0
        req.header.policy = RequestPolicy()
        req.header.policy.priority = 0
        req.header.policy.noreply = False
        req.parameter = parameter
        return req

    def _command_callback(self, msg):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f'Invalid command JSON: {msg.data}')
            return

        action = cmd.get('action', '')
        self.get_logger().info(f'Received command: {action}')

        if action == 'move':
            vx = float(cmd.get('vx', 0.0))
            vy = float(cmd.get('vy', 0.0))
            vyaw = float(cmd.get('vyaw', 0.0))
            param = json.dumps({'x': vx, 'y': vy, 'z': vyaw})
            req = self._build_request(API_ID['move'], param)
            self.sport_pub.publish(req)

        elif action == 'euler':
            roll = float(cmd.get('roll', 0.0))
            pitch = float(cmd.get('pitch', 0.0))
            yaw = float(cmd.get('yaw', 0.0))
            param = json.dumps({'x': roll, 'y': pitch, 'z': yaw})
            req = self._build_request(API_ID['euler'], param)
            self.sport_pub.publish(req)

        elif action == 'speed_level':
            level = int(cmd.get('level', 0))
            param = json.dumps({'data': level})
            req = self._build_request(API_ID['speed_level'], param)
            self.sport_pub.publish(req)

        elif action in API_ID:
            param = ''
            if 'flag' in cmd:
                param = json.dumps({'data': cmd['flag']})
            req = self._build_request(API_ID[action], param)
            self.sport_pub.publish(req)

        else:
            self.get_logger().warn(f'Unknown action: {action}')

    def _state_callback(self, msg):
        state = {
            'mode': int(msg.mode),
            'progress': float(msg.progress),
            'gait_type': int(msg.gait_type),
            'body_height': float(msg.body_height),
            'foot_raise_height': float(msg.foot_raise_height),
            'position': [float(v) for v in msg.position],
            'velocity': [float(v) for v in msg.velocity],
            'yaw_speed': float(msg.yaw_speed),
            'imu': {
                'rpy': [float(v) for v in msg.imu_state.rpy],
                'gyroscope': [float(v) for v in msg.imu_state.gyroscope],
                'accelerometer': [float(v) for v in msg.imu_state.accelerometer],
                'temperature': int(msg.imu_state.temperature),
            },
            'foot_force': [int(v) for v in msg.foot_force],
            'range_obstacle': [float(v) for v in msg.range_obstacle],
            'error_code': int(msg.error_code),
        }
        self.latest_state = state

        out = String()
        out.data = json.dumps(state)
        self.state_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RobotControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
