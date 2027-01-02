#!/usr/bin/env python3
"""Small live Wayfinder viewer, following Rerun's ROS 2 Python example."""

import numpy as np
from numpy.lib.recfunctions import structured_to_unstructured
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
try:
    import rerun as rr
    import rerun.blueprint as rrb
except ModuleNotFoundError as error:
    if error.name not in ("rerun", "rerun.blueprint"):
        raise
    raise SystemExit(
        "Rerun SDK not found. Run in a development container with "
        "/opt/wayfinder-rerun installed, or activate an environment with rerun-sdk==0.39.0."
    ) from error
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage


class WayfinderRerun(Node):
    def __init__(self):
        super().__init__("wayfinder_rerun")
        rr.init("wayfinder_slam", spawn=True)
        rr.send_blueprint(rrb.Blueprint(rrb.Spatial3DView(name="Wayfinder", origin="/map")))

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, "/tf", self.log_transforms, 100)
        self.create_subscription(TFMessage, "/tf_static", self.log_static_transforms, latched)
        self.create_subscription(PointCloud2, "/slam/map/point_cloud", self.log_map, latched)
        self.create_subscription(PointCloud2, "/slam/sensors/registered_point_cloud", self.log_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Path, "/slam/trajectory/path_T_map_robot", self.log_path, 10)
        self.create_subscription(PoseStamped, "/slam/trajectory/T_map_robot", self.log_pose, 10)

    def set_stamp(self, stamp):
        rr.set_time("ros_time", timestamp=np.datetime64(Time.from_msg(stamp).nanoseconds, "ns"))

    def log_transforms(self, message, static=False):
        for transform in message.transforms:
            self.set_stamp(transform.header.stamp)
            t = transform.transform.translation
            q = transform.transform.rotation
            rr.log("transforms", rr.Transform3D(translation=[t.x, t.y, t.z],
                   rotation=rr.Quaternion(xyzw=[q.x, q.y, q.z, q.w]),
                   parent_frame=transform.header.frame_id, child_frame=transform.child_frame_id),
                   static=static)

    def log_static_transforms(self, message):
        self.log_transforms(message, static=True)

    def log_points(self, message, entity, color):
        self.set_stamp(message.header.stamp)
        points = point_cloud2.read_points(message, field_names=["x", "y", "z"], skip_nans=True)
        rr.log(entity, rr.Points3D(structured_to_unstructured(points), colors=color, radii=0.03))
        rr.log(entity, rr.CoordinateFrame(frame=message.header.frame_id))

    def log_map(self, message):
        self.log_points(message, "map", [180, 180, 180])

    def log_cloud(self, message):
        self.log_points(message, "registered_cloud", [255, 150, 0])

    def log_path(self, message):
        self.set_stamp(message.header.stamp)
        positions = [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in message.poses]
        rr.log("trajectory", rr.LineStrips3D([positions] if positions else [], colors=[0, 160, 255], radii=0.05))
        rr.log("trajectory", rr.CoordinateFrame(frame=message.header.frame_id))

    def log_pose(self, message):
        self.set_stamp(message.header.stamp)
        p = message.pose.position
        rr.log("robot", rr.Points3D([[p.x, p.y, p.z]], colors=[255, 0, 0], radii=0.25))
        rr.log("robot", rr.CoordinateFrame(frame=message.header.frame_id))


def main():
    rclpy.init()
    node = WayfinderRerun()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
