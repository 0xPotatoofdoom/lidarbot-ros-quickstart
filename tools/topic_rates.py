#!/usr/bin/env python3
"""Message rates of several topics from one node (ros2 topic hz starts a ~70 MB process per topic).

    ROS_DOMAIN_ID=77 python3 tools/topic_rates.py                 # the rover's main topics
    ROS_DOMAIN_ID=77 python3 tools/topic_rates.py /imu /scan -t 30
"""
import argparse
import time
from collections.abc import Callable

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

DEFAULT_TOPICS = ["/imu", "/odom_raw", "/scan", "/power", "/battery_guard", "/rail_voltage", "/odom",
                  "/joint_states"]
DISCOVERY_S = 8.0   # topics from the rover board can take longer than 3 s to appear


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("topics", nargs="*", default=DEFAULT_TOPICS)
    ap.add_argument("-t", "--seconds", type=float, default=15.0, help="how long to count")
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("topic_rates")
    deadline = time.monotonic() + DISCOVERY_S
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    types = dict(node.get_topic_names_and_types())

    counts = {t: 0 for t in args.topics}

    def counter(topic: str) -> Callable[[object], None]:
        def on_msg(_msg: object) -> None:
            counts[topic] += 1
        return on_msg

    for t in args.topics:
        if t in types:
            node.create_subscription(get_message(types[t][0]), t, counter(t), qos_profile_sensor_data)

    start = time.monotonic()
    while time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = time.monotonic() - start

    for t in args.topics:
        rate = "not found" if t not in types else f"{counts[t] / elapsed:6.1f} Hz"
        print(f"{t:16s} {rate}")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
