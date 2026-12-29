#!/usr/bin/env python3
"""The online detector must reproduce the offline CSV for the same bag, frame by frame."""
import csv
import sys
import time

import rosbag
import rospy
from line_approach.msg import LineSighting
from rosgraph_msgs.msg import Clock

bag, offline_csv, result = rospy.myargv()[1:4]
with open(offline_csv, newline="") as fp:
    offline = list(csv.DictReader(fp))
online = []
rospy.init_node("check")
sub = rospy.Subscriber("/line_detector/sighting", LineSighting, online.append, queue_size=50)
deadline = time.monotonic() + 40
while time.monotonic() < deadline and not sub.get_num_connections():
    time.sleep(0.05)
# Pace on the monotonic clock. Never catch up by bursting after a host stall.
with rosbag.Bag(bag) as recording:
    messages = list(recording.read_messages(topics=["/ekf/ekf_odom", "/laserMapping/cloud_registered_body",
                                                    "/camera/color/image_raw"]))
clock = rospy.Publisher("/clock", Clock, queue_size=100)
publishers = {}
for topic, m, _ in messages:
    if topic not in publishers:
        publishers[topic] = rospy.Publisher(topic, type(m), queue_size=100)
while time.monotonic() < deadline and not all(
        p.get_num_connections() for p in [clock, *publishers.values()]):
    time.sleep(0.05)
previous = messages[0][2]
clock.publish(Clock(previous))
time.sleep(1)
for topic, m, at in messages:
    time.sleep(max(0.0, (at - previous).to_sec()))
    previous = at
    clock.publish(Clock(at))
    publishers[topic].publish(m)
while time.monotonic() < deadline and len(online) < len(offline) and not rospy.is_shutdown():
    time.sleep(0.05)
errors = [] if len(online) == len(offline) else [f"{len(online)} online frames, {len(offline)} offline"]
for i, (a, b) in enumerate(zip(online, offline)):
    if a.status != b["status"]:
        errors.append(f"frame {i}: {a.status} online, {b['status']} offline")
    elif a.confirmed:
        pairs = [(a.gap, b["gap_m"]), (a.lateral, b["lateral_m"]), (a.yaw, b["yaw_error_rad"]),
                 (a.foot.x, b["foot_x"]), (a.foot.y, b["foot_y"]), (a.foot.z, b["foot_z"])]
        if any(abs(x - float(y)) > 1e-4 for x, y in pairs):  # the bag heading is zero
            errors.append(f"frame {i}: pose differs {pairs}")
text = "\n".join(errors) if errors else f"PASS online replay, {len(online)} frames match offline"
print(text, flush=True)
with open(result, "w") as fp:
    fp.write(text + "\n")
sys.exit(bool(errors))
