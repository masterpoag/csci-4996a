#!/usr/bin/env python3
"""Quick runtime check for the combined iris + r1_rover + SLAM launch."""

import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException


class RuntimeCheck(Node):
    def __init__(self):
        super().__init__("sim_runtime_check")
        self.set_parameters([Parameter("use_sim_time", value=True)])
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.image = None
        self.scan = None
        self.map = None
        self.create_subscription(Image, "/r1_rover/camera/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/r1_rover/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.on_map,
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            ),
        )

    def on_image(self, msg):
        self.image = msg

    def on_scan(self, msg):
        self.scan = msg

    def on_map(self, msg):
        self.map = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)

    def tf(self, source, target, stamp):
        last = None
        for _ in range(5):
            try:
                tr = self.buf.lookup_transform(
                    source, target, stamp, timeout=Duration(seconds=1.5)
                )
                t = tr.transform.translation
                return f"OK ({t.x:.3f}, {t.y:.3f}, {t.z:.3f})"
            except (LookupException, ConnectivityException, ExtrapolationException) as exc:
                last = type(exc).__name__
                self.spin_for(1.0)
        return f"FAIL {last}"


def main():
    rclpy.init()
    node = RuntimeCheck()
    node.spin_for(25.0)

    if node.image is None:
        print("r1 camera image: MISSING")
    else:
        a = np.frombuffer(node.image.data, dtype=np.uint8).reshape(
            node.image.height, node.image.width, 3
        )
        print(
            "r1 camera image:",
            node.image.header.frame_id,
            f"{node.image.width}x{node.image.height}",
            f"mean={a.mean():.1f}",
            f"std={a.std():.1f}",
            f"range={a.min()}-{a.max()}",
        )
        stamp = Time.from_msg(node.image.header.stamp)
        print("TF r1_rover/base_link -> r1_rover/camera_link:",
              node.tf("r1_rover/base_link", "r1_rover/camera_link", stamp))

    if node.scan is None:
        print("r1 scan: MISSING")
    else:
        ranges = [float(r) for r in node.scan.ranges]
        valid = [r for r in ranges if 0.05 < r < 11.9]
        print("r1 scan:", node.scan.header.frame_id,
              f"samples={len(ranges)}", f"valid={len(valid)}",
              f"min={min(valid) if valid else None}")

    if node.map is None:
        print("SLAM map: MISSING")
    else:
        print("SLAM map:", node.map.header.frame_id,
              f"{node.map.info.width}x{node.map.info.height}",
              f"resolution={node.map.info.resolution}")

    now = Time()
    print("TF map -> r1_rover/base_link:", node.tf("map", "r1_rover/base_link", now))
    print("TF map -> base_link (drone):", node.tf("map", "base_link", now))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
