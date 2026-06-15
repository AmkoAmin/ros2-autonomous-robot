#!/usr/bin/env python3
import os
import ast
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from lilac_fundamentals.srv import MoveToPosition


class GoldPublisher(Node):
    def __init__(self) -> None:
        super().__init__("gold_position_publisher")
        self.client = self.create_client(MoveToPosition, "plan_path")
        self.gold_locations = self._read_gold_locations()
        self.get_logger().info(f"Loaded gold locations: {self.gold_locations}")

        self.timer = self.create_timer(1.0, self._send_next_goal)
        self._index = 0

    def _read_gold_locations(self) -> list:
        package_share = get_package_share_directory("lilac_fundamentals")
        filename = os.path.join(package_share, "gold.txt")

        with open(filename, "r", encoding="utf-8") as gold_file:
            gold_source = gold_file.read()

        # Safer than exec() since this file has no special tokens like T/B/L/R
        gold_layout = ast.literal_eval(gold_source)
        return gold_layout

    def _send_next_goal(self) -> None:
        if self._index >= len(self.gold_locations):
            self.get_logger().info("All gold locations sent.")
            self.timer.cancel()
            return

        if not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("plan_path service not available yet.")
            return

        row, col = self.gold_locations[self._index]

        request = MoveToPosition.Request()
        request.row = row
        request.column = col

        self.get_logger().info(f"Sending goal ({row},{col})")
        self.client.call_async(request)

        self._index += 1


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