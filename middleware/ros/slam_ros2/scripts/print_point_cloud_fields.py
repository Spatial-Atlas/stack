#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2


class PointCloudPrinter(Node):
    def __init__(self):
        super().__init__("point_cloud_printer")
        self.subscription = self.create_subscription(
            PointCloud2,
            "/rslidar_points",  # Replace with your topic name
            self.listener_callback,
            10,
        )

    def listener_callback(self, msg):
        print(msg.header)

        field_names = [field.name for field in msg.fields]
        print("Fields:", field_names)

        # Read all fields
        points = pc2.read_points(msg, field_names=None, skip_nans=True)

        print("--- Printing first 10 points ---")
        for i, point in enumerate(points):
            if i >= 30:
                break
            print(f"Point {i}: {dict(zip(field_names, point))}")


def main(args=None):
    rclpy.init(args=args)

    node = PointCloudPrinter()

    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
