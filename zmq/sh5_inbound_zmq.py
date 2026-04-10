import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import zmq
import traceback


CONTROLLER_CONFIG = {
    'arm_l': {
        'topic': '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory',
        'joint_names': [f'arm_l_joint{i}' for i in range(1, 8)],
    },
    'arm_r': {
        'topic': '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory',
        'joint_names': [f'arm_r_joint{i}' for i in range(1, 8)],
    },
    'hand_l': {
        'topic': '/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory',
        'joint_names': [f'finger_l_joint{i}' for i in range(1, 21)],
    },
    'hand_r': {
        'topic': '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory',
        'joint_names': [f'finger_r_joint{i}' for i in range(1, 21)],
    },
    'head': {
        'topic': '/leader/joystick_controller_left/joint_trajectory',
        'joint_names': ['head_joint1', 'head_joint2'],
    },
    'lift': {
        'topic': '/leader/joystick_controller_right/joint_trajectory',
        'joint_names': ['lift_joint'],
    },
}


class SH5ZMQRosBridge(Node):
    def __init__(self):
        super().__init__('sh5_zmq_ros2_bridge_node')

        # --- ZMQ SUB setup ---
        ip_addr = '192.168.6.100'
        port = 5561

        self.zmq_ctx = zmq.Context()
        self.socket = self.zmq_ctx.socket(zmq.SUB)
        self.socket.setsockopt(zmq.CONFLATE, 1)
        self.socket.set_hwm(1)
        self.socket.setsockopt(zmq.SUBSCRIBE, b'')
        self.socket.connect(f'tcp://{ip_addr}:{port}')
        self.get_logger().info(f'[SUB] Connected to tcp://{ip_addr}:{port}')

        # --- ROS publishers (one per controller module) ---
        self.traj_pubs = {}
        for module, cfg in CONTROLLER_CONFIG.items():
            self.traj_pubs[module] = self.create_publisher(
                JointTrajectory, cfg['topic'], 10
            )
            self.get_logger().info(f'  Publisher: {cfg["topic"]}')

        # --- 100Hz timer ---
        self.timer = self.create_timer(1.0 / 100.0, self.on_timer)

        self.get_logger().info('SH5 ZMQ ROS2 Bridge ready (100Hz)')

    def on_timer(self):
        try:
            data = self.socket.recv_pyobj(flags=zmq.NOBLOCK)
        except zmq.Again:
            return
        except Exception as e:
            self.get_logger().error(f'ZMQ recv error: {e}')
            return

        for module, cfg in CONTROLLER_CONFIG.items():
            positions = data.get(module)
            if positions is None:
                continue

            msg = JointTrajectory()
            msg.header.stamp.sec = 0
            msg.header.stamp.nanosec = 0
            msg.joint_names = cfg['joint_names']

            point = JointTrajectoryPoint()
            point.positions = [float(p) for p in positions]
            point.time_from_start = Duration(sec=0, nanosec=0)
            msg.points = [point]

            self.traj_pubs[module].publish(msg)


def main():
    rclpy.init()
    node = SH5ZMQRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Unexpected error in main: {e}')
        print(f'Traceback: {traceback.format_exc()}')
    finally:
        node.get_logger().info('Shutting down SH5 ZMQ ROS2 bridge...')
        node.socket.close()
        node.destroy_node()
        rclpy.shutdown()
        node.zmq_ctx.term()


if __name__ == '__main__':
    main()
