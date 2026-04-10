import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from control_msgs.msg import DynamicJointState

import os
import time
import zmq
import traceback
import platform
import subprocess


JOINT_GROUPS = {
    'lift':   ['lift_joint'],
    'head':   ['head_joint1', 'head_joint2'],
    'arm_l':  [f'arm_l_joint{i}' for i in range(1, 8)],
    'hand_l': [f'finger_l_joint{i}' for i in range(1, 21)],
    'arm_r':  [f'arm_r_joint{i}' for i in range(1, 8)],
    'hand_r': [f'finger_r_joint{i}' for i in range(1, 21)],
}

ALL_JOINT_NAMES = []
for names in JOINT_GROUPS.values():
    ALL_JOINT_NAMES.extend(names)

SENSOR_MAP = {
    'finger_l_sensor1': ('left', 'thumb'),
    'finger_l_sensor2': ('left', 'index'),
    'finger_l_sensor3': ('left', 'middle'),
    'finger_l_sensor4': ('left', 'ring'),
    'finger_l_sensor5': ('left', 'pinky'),
    'finger_r_sensor1': ('right', 'thumb'),
    'finger_r_sensor2': ('right', 'index'),
    'finger_r_sensor3': ('right', 'middle'),
    'finger_r_sensor4': ('right', 'ring'),
    'finger_r_sensor5': ('right', 'pinky'),
}

PRESSURE_INTERFACES = [f'Present Pressure {i}' for i in range(1, 10)]


def get_ip_address():
    system_name = platform.system()
    if system_name == 'Darwin':
        result = subprocess.run(
            ['ipconfig', 'getifaddr', 'en0'], capture_output=True, text=True
        )
        return result.stdout.strip() if result.returncode == 0 else None
    elif system_name == 'Linux':
        result = subprocess.run(['hostname', '-I'], capture_output=True, text=True)
        if result.returncode != 0:
            return None
        ip_list = result.stdout.strip().split()
        return ip_list[0] if ip_list else None
    else:
        return None


class SH5OutboundZMQ(Node):
    def __init__(self):
        super().__init__('sh5_outbound_zmq_node')

        self.joint_positions = {}
        self.sensor_data = {
            'left':  {finger: [0.0] * 9 for finger in ['thumb', 'index', 'middle', 'ring', 'pinky']},
            'right': {finger: [0.0] * 9 for finger in ['thumb', 'index', 'middle', 'ring', 'pinky']},
        }
        self.joint_state_received = False
        self.sensor_state_received = False

        # --- ZMQ PUB setup ---
        port = 5560
        ip_addr = get_ip_address()
        pid = os.getpid()

        self.zmq_ctx = zmq.Context()
        self.socket = self.zmq_ctx.socket(zmq.PUB)
        self.socket.set_hwm(1)
        self.socket.bind(f'tcp://*:{port}')
        self.get_logger().info(f'[PUB] PID {pid}, IP {ip_addr}, PORT {port}')
        time.sleep(1.0)

        # --- ROS subscriptions ---
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        self.create_subscription(
            DynamicJointState, '/dynamic_joint_states', self.dynamic_joint_state_callback, 10
        )

        # --- 100Hz timer ---
        self.timer = self.create_timer(1.0 / 100.0, self.timer_callback)

        self.get_logger().info('SH5 Outbound ZMQ ready (100Hz)')

    def joint_state_callback(self, msg):
        name_to_pos = dict(zip(msg.name, msg.position))
        self.joint_positions.update(name_to_pos)
        self.joint_state_received = True

    def dynamic_joint_state_callback(self, msg):
        for jname, iv in zip(msg.joint_names, msg.interface_values):
            if jname not in SENSOR_MAP:
                continue
            side, finger = SENSOR_MAP[jname]
            iface_to_val = dict(zip(iv.interface_names, iv.values))
            self.sensor_data[side][finger] = [
                iface_to_val.get(p, 0.0) for p in PRESSURE_INTERFACES
            ]
        self.sensor_state_received = True

    def timer_callback(self):
        if not self.joint_state_received:
            return

        joints_dict = {}
        for group_name, joint_names in JOINT_GROUPS.items():
            positions = [self.joint_positions.get(n, 0.0) for n in joint_names]
            joints_dict[group_name] = {
                'name': joint_names,
                'position': positions,
            }

        state = {
            'joints': joints_dict,
            'sensors': self.sensor_data,
        }

        try:
            self.socket.send_pyobj(state, flags=zmq.NOBLOCK)
        except zmq.Again:
            pass


def main():
    rclpy.init()
    node = SH5OutboundZMQ()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Unexpected error in main: {e}')
        print(f'Traceback: {traceback.format_exc()}')
    finally:
        node.get_logger().info('Shutting down SH5 outbound ZMQ...')
        node.socket.close()
        node.destroy_node()
        rclpy.shutdown()
        node.zmq_ctx.term()


if __name__ == '__main__':
    main()
