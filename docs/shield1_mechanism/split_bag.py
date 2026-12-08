"""Preserve original Livox and IMU messages inside the pre-registered outbound cut."""
import sys
import rosbag

FIRST_OUTPUT_NS = 1706671289699506000
FREEZE_NS = 1706671529700000000
with rosbag.Bag(sys.argv[1]) as source, rosbag.Bag(sys.argv[2], "w") as prefix:
    for topic, message, receive in source.read_messages(topics=("/livox/lidar", "/livox/imu")):
        stamp = message.header.stamp.to_nsec()
        if topic == "/livox/lidar":
            stamp += max(point.offset_time for point in message.points)
        # Retain a terminal IMU bracket but no LiDAR sample crossing the freeze.
        if stamp < FREEZE_NS + (20_000_000 if topic == "/livox/imu" else 0):
            prefix.write(topic, message, receive)
        if receive.to_nsec() > FREEZE_NS + 1_000_000_000:
            break
