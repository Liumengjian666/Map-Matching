#!/usr/bin/env python3
"""Apply ENWIDE's calibrated sensor-to-IMU translation in the frozen ROS1 bridge."""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import rospy

docs = Path(__file__).resolve().parents[2]
previous = next(docs.glob("*t11_independent*")) / "ros1" / "live_t11.py"
spec = importlib.util.spec_from_file_location("t11_ros", previous)
t11 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(t11)


def main():
    rospy.init_node("r4_live")
    calibration = json.loads(Path(rospy.get_param("~ouster_metadata")).read_text())
    sensor_from_imu = np.asarray(calibration["imu_intrinsics"]["imu_to_sensor_transform"],
                                 dtype=float).reshape(4, 4)
    sensor_from_imu[:3, 3] *= .001
    imu_from_sensor = np.linalg.inv(sensor_from_imu)
    prefix = next(t11.legacy.bridge_module.HERE.parent.glob("p64_r3_q11_r5_fusionportable*"))
    sys.path.insert(0, str(prefix))
    import prepare_prefix_replay
    original = prepare_prefix_replay.pointcloud_xyzi

    def points_in_imu(message):
        points = original(message)
        points[:, :3] = points[:, :3] @ imu_from_sensor[:3, :3].T + imu_from_sensor[:3, 3]
        return points

    if not rospy.get_param("~normalized_input", False):
        prepare_prefix_replay.pointcloud_xyzi = points_in_imu
    node = t11.Live()
    node.loop()
    rospy.spin()


if __name__ == "__main__":
    main()
