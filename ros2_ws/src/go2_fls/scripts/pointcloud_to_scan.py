#!/usr/bin/env python3
"""Convert /velodyne_points (PointCloud2) to /scan (LaserScan) for slam_toolbox.

The VLP-16 sits ~0.45 m above the ground. Every downward-pointing beam will
eventually hit the floor at some range — an elevation-angle filter alone does
not help because even a -5° beam hits the ground at ~5 m, creating a ring.

The correct fix is a z-height threshold in the velodyne frame:
  ground plane z_velodyne ≈ -0.45 m  →  cut at Z_MIN = -0.25 m
This keeps points hitting objects at ≥ 20 cm above the ground (walls, chairs,
tables) and discards the ground plane entirely regardless of beam angle.
Output frame matches the input cloud frame (velodyne).
"""
import math
import struct

import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, PointCloud2


NUM_BEAMS = 440
ANGLE_MIN = -math.pi
ANGLE_MAX =  math.pi
RANGE_MIN =  0.5
RANGE_MAX = 20.0

# The velodyne sensor is ~0.45 m above the ground.
# Ground plane in velodyne frame: z ≈ -0.45 m.
# Keep only points above this threshold → objects at ≥ ~20 cm above ground.
Z_MIN_VELODYNE = -0.25   # m  (cuts out ground, keeps walls/furniture)
Z_MAX_VELODYNE =  2.0    # m  (ignore ceiling returns)


class PointcloudToScan(Node):
    def __init__(self):
        super().__init__('pointcloud_to_scan')
        self._scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.create_subscription(PointCloud2, 'velodyne_points', self._cb, 10)
        self._angle_inc = (ANGLE_MAX - ANGLE_MIN) / NUM_BEAMS
        self.get_logger().info(
            f'pointcloud_to_scan ready  z_filter=[{Z_MIN_VELODYNE}, {Z_MAX_VELODYNE}] m'
        )

    def _cb(self, msg: PointCloud2):
        # Parse xyz from the PointCloud2 field offsets (x=0, y=4, z=8, float32)
        point_step = msg.point_step
        data       = msg.data

        ranges = np.full(NUM_BEAMS, np.inf)

        for i in range(msg.width * msg.height):
            offset = i * point_step
            x, y, z = struct.unpack_from('fff', data, offset)
            if not math.isfinite(x):
                continue

            # Height filter: drop ground-plane and ceiling hits.
            if z < Z_MIN_VELODYNE or z > Z_MAX_VELODYNE:
                continue

            r_horiz = math.hypot(x, y)
            if r_horiz < RANGE_MIN or r_horiz > RANGE_MAX:
                continue

            angle = math.atan2(y, x)
            idx = int((angle - ANGLE_MIN) / self._angle_inc)
            if 0 <= idx < NUM_BEAMS and r_horiz < ranges[idx]:
                ranges[idx] = r_horiz

        # Replace inf with 0.0 (slam_toolbox treats 0 as invalid/max)
        ranges[np.isinf(ranges)] = 0.0

        scan = LaserScan()
        scan.header.stamp    = msg.header.stamp
        scan.header.frame_id = msg.header.frame_id
        scan.angle_min       = ANGLE_MIN
        scan.angle_max       = ANGLE_MAX
        scan.angle_increment = self._angle_inc
        scan.time_increment  = 0.0
        scan.scan_time       = 0.1
        scan.range_min       = RANGE_MIN
        scan.range_max       = RANGE_MAX
        scan.ranges          = ranges.tolist()
        self._scan_pub.publish(scan)


def main():
    rclpy.init()
    node = PointcloudToScan()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
