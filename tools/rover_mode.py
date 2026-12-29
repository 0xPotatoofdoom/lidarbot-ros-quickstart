"""Announce what a tool is doing on /rover_mode, for the rover's display (onboard/display/compass.py).

    from rover_mode import ModeBeacon
    ModeBeacon(node, "EXPLORING")      # publishes once a second while the node spins

The display drops a mode it hasn't heard for 3 s, so a tool that exits or crashes clears it
by itself. Keep labels short (12 characters at most) and upper case.
"""
from std_msgs.msg import String


class ModeBeacon:
    def __init__(self, node, label: str, period: float = 1.0) -> None:
        self.msg = String(data=label)
        self.pub = node.create_publisher(String, "/rover_mode", 10)
        self.pub.publish(self.msg)
        self.timer = node.create_timer(period, lambda: self.pub.publish(self.msg))

    def set(self, label: str) -> None:
        self.msg = String(data=label)
        self.pub.publish(self.msg)
