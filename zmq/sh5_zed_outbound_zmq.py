import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

import os
import time
import zmq
import traceback
import platform
import subprocess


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


class SH5ZedOutboundZMQ(Node):
    def __init__(self):
        super().__init__('sh5_zed_outbound_zmq_node')

        # --- ZMQ PUB setup ---
        port = 5570
        ip_addr = get_ip_address()
        pid = os.getpid()

        self.zmq_ctx = zmq.Context()
        self.socket = self.zmq_ctx.socket(zmq.PUB)
        self.socket.set_hwm(1)
        self.socket.bind(f'tcp://*:{port}')
        self.get_logger().info(f'[PUB] PID {pid}, IP {ip_addr}, PORT {port}')
        time.sleep(1.0)

        # --- ROS subscription ---
        self.create_subscription(
            CompressedImage,
            '/zed/zed_node/stereo/image_rect_color/compressed',
            self.image_callback,
            10,
        )

        self.get_logger().info('SH5 ZED Outbound ZMQ ready')

    def image_callback(self, msg):
        stamp = msg.header.stamp
        timestamp = stamp.sec + stamp.nanosec * 1e-9

        payload = {
            'format': msg.format,
            'data': bytes(msg.data),
            'timestamp': timestamp,
        }

        try:
            self.socket.send_pyobj(payload, flags=zmq.NOBLOCK)
        except zmq.Again:
            pass


def main():
    rclpy.init()
    node = SH5ZedOutboundZMQ()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Unexpected error in main: {e}')
        print(f'Traceback: {traceback.format_exc()}')
    finally:
        node.get_logger().info('Shutting down SH5 ZED outbound ZMQ...')
        node.socket.close()
        node.destroy_node()
        rclpy.shutdown()
        node.zmq_ctx.term()


if __name__ == '__main__':
    main()
