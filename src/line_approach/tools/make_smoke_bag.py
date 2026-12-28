#!/usr/bin/env python3
"""Write eight deterministic sensor frames for offline Noetic replay, no master."""

import argparse
import random

import rosbag
from genpy import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header


def clouds(stamp, rng):
    points = []
    for y, z in [(0.15, 4.0), (-1.3, 3.4)]:
        for sign in (-1, 1):
            for i in range(83):
                x = sign * (1.6 + 0.05 * i)
                points.append((x, y + rng.gauss(0, 0.002),
                               z + 0.004 * x * x + rng.gauss(0, 0.002)))
    rng.shuffle(points)
    body = [(x, y, z - 2.2) for x, y, z in points]  # odometry below is a pure 2.2 m lift
    return (create_cloud_xyz32(Header(stamp=stamp, frame_id="world"), points),
            create_cloud_xyz32(Header(stamp=stamp, frame_id="imu"), body))


def image(stamp, target_y):
    # Up-facing rectified pinhole, image top points along body +X.
    u = round(319.5 + 450 * target_y / (4.0 - 2.2))
    row = bytearray(bytes((235, 209, 174)) * 640)
    row[3 * (u - 2):3 * (u + 3)] = bytes((28, 31, 33)) * 5
    return Image(header=Header(stamp=stamp, frame_id="camera_color_optical_frame"),
                 width=640, height=480, encoding="bgr8", step=640 * 3,
                 data=bytes(row) * 480)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", help="Output .bag file (overwritten)")
    args = parser.parse_args()
    rng = random.Random(27)
    with rosbag.Bag(args.output, "w") as bag:
        for i in range(8):
            start_ns = i * 100_000_000
            odom = Odometry(header=Header(stamp=Time(100, start_ns), frame_id="world"),
                            child_frame_id="base_link")
            odom.pose.pose.position.z = 2.2
            odom.pose.pose.orientation.w = 1.0
            points, body = clouds(Time(100, start_ns + 8_000_000), rng)
            rgb = image(Time(100, start_ns + 18_000_000), 0.15 + (0.22 if i == 7 else 0))
            bag.write("/ekf/ekf_odom", odom, odom.header.stamp)
            bag.write("/laserMapping/cloud_registered", points, points.header.stamp)
            bag.write("/laserMapping/cloud_registered_body", body, body.header.stamp)
            bag.write("/camera/color/image_raw", rgb, rgb.header.stamp)
    print("8 synthetic frames, lateral 0.15 m, top gap 1.50 m, final image shifted +0.22 m")


if __name__ == "__main__":
    main()
