# SPDX-License-Identifier: GPL-3.0-or-later
"""Convert 2D LaserScan messages into PointCloud2 for RTAB-Map cloud fusion (ADR-0029)."""

from __future__ import annotations

import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

_POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
]
# Match PCL pcl::PointXYZ 16-byte stride (x, y, z, pad) so rtabmap_util/point_cloud_aggregator
# can concatenate lidar_cloud with point_cloud_xyz's 16-byte PointXYZ clouds without row_step corruption.
_POINT_STRUCT = struct.Struct("<ffff")


def laser_scan_to_point_cloud2(msg: LaserScan) -> PointCloud2:
    """Project a 2D LaserScan into a dense 16-byte-aligned XYZ PointCloud2 in the scan's frame."""
    chunks: list[bytes] = []
    angle = msg.angle_min
    increment = msg.angle_increment
    r_min = msg.range_min
    r_max = msg.range_max

    for r in msg.ranges:
        if math.isfinite(r) and r_min <= r <= r_max:
            chunks.append(_POINT_STRUCT.pack(r * math.cos(angle), r * math.sin(angle), 0.0, 0.0))
        angle += increment

    cloud = PointCloud2()
    cloud.header = msg.header
    cloud.height = 1
    cloud.width = len(chunks)
    cloud.fields = _POINT_FIELDS
    cloud.is_bigendian = False
    cloud.point_step = _POINT_STRUCT.size
    cloud.row_step = _POINT_STRUCT.size * len(chunks)
    cloud.is_dense = True
    cloud.data = b"".join(chunks)
    return cloud


class ScanToCloudNode(Node):
    """Project sensor_msgs/LaserScan onto sensor_msgs/PointCloud2 using SensorDataQoS."""

    def __init__(self) -> None:
        super().__init__("scan_to_cloud")
        self._pub = self.create_publisher(PointCloud2, "scan_cloud", qos_profile_sensor_data)
        self._sub = self.create_subscription(
            LaserScan,
            "scan",
            self._on_scan,
            qos_profile_sensor_data,
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self._pub.publish(laser_scan_to_point_cloud2(msg))


def main(args: list[str] | None = None) -> None:
    """Run the scan_to_cloud node."""
    rclpy.init(args=args)
    node = ScanToCloudNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
