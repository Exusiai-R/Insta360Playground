import argparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class EchoAzimuth(Node):
    def __init__(self, topic):
        super().__init__("echo_yolo_azimuth")
        self.create_subscription(String, topic, self.callback, 10)
        self.get_logger().info(f"Echoing {topic}")

    def callback(self, msg):
        print(msg.data, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/insta360/yolo/azimuths")
    args = parser.parse_args()
    rclpy.init()
    node = EchoAzimuth(args.topic)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
