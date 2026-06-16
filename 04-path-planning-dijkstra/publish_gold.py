#!/usr/bin/env python3
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node

from std_msgs.msg import Int32MultiArray


class GoldPublisher(Node):
    """Publishes gold locations + pickup sites the same way publish_map.py
    publishes the map: read once from a text file, republish on a timer.

    Both topics carry a flat [row, col, row, col, ...] Int32MultiArray, which
    the dijkstra node pairs back up into coordinates.
    """

    def __init__(self) -> None:
        super().__init__("gold_publisher")

        self.gold_pub = self.create_publisher(Int32MultiArray, "gold", 1)
        self.pickup_pub = self.create_publisher(Int32MultiArray, "pickup", 1)

        self.gold_msg = self._load("gold.txt")
        self.pickup_msg = self._load("pickup.txt")

        self.timer = self.create_timer(1.0, self._publish)
        self.get_logger().info(
            f"Publishing gold={self.gold_msg.data} pickup={self.pickup_msg.data}"
        )

    def _load(self, filename: str) -> Int32MultiArray:
        package_share = get_package_share_directory("lilac_fundamentals")
        path = os.path.join(package_share, filename)
        with open(path, "r", encoding="utf-8") as f:
            source = f.read()

        # File holds e.g. "[[0,1], [3,1], ...]" — eval to a nested list, then
        # flatten to [row, col, row, col, ...].
        coords = eval(source, {}, {})
        flat = [int(v) for pair in coords for v in pair]

        msg = Int32MultiArray()
        msg.data = flat
        return msg

    def _publish(self) -> None:
        self.gold_pub.publish(self.gold_msg)
        self.pickup_pub.publish(self.pickup_msg)


def main() -> None:
    rclpy.init()
    node = GoldPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
