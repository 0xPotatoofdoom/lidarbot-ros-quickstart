#!/usr/bin/env python3
"""Gamepad menu: pick and run the rover's modes, shown on the round display.

  START        open / close the menu
  D-pad        up / down through it
  CROSS (X)    run the selected mode
  CIRCLE (O)   close the menu; with a mode running, stop it
  L1           (the drive deadman) also stops an autonomous mode: driving by hand always wins

Modes:
  EXPLORE      map the house (slam + frontier_explore with 2 revisit passes), then save the map
  PATROL       drive the map's waypoints over and over, recording a sensor log (/scan, /odom,
               /imu, /tf, battery, /joy: mcap, zstd, 2 min files moved to courage as they close)
               and stills: dataset gathering
  MANUAL       the left stick drives without holding L1 (R1 for fast); the right stick still aims
               the camera. A lidar guard stops it driving into things it can see; the firmware
               stops the wheels 0.5 s after the commands stop (gamepad or Pi gone)
  GO HOME      along the taught route (tools/home_route.py)
  TEACH HOME   record a new route home while you drive
  STOP         stop whatever is running

Modes run the tools in ~/lidarbot/tools as child processes, which announce themselves on
/rover_mode as before (EXPLORING, GOING HOME, ...). EXPLORE starts slam_toolbox first if it isn't
running, and when the explorer ends saves the map (~/lidarbot/maps/auto_YYYY-MM-DD_HHMM) and moves
it and any photos to courage (see the Lidarbot Data & Compute Workflow page in Notion).

The menu's state goes out on /rover_menu (std_msgs/String, JSON) for onboard/display/compass.py:
{"open": bool, "items": [...], "sel": int, "running": label or null, "note": text}.
"""
from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
import math

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import String

TOOLS = Path.home() / "lidarbot/tools"
MAPS = Path.home() / "lidarbot/maps"
SLAM_PARAMS = Path.home() / "lidarbot/config/slam_toolbox.yaml"
B_CROSS, B_CIRCLE, B_L1, B_START = 0, 1, 6, 11          # /joy button indices (firmware gamepad.h order)
AX_DPAD_Y = 7                                            # /joy axis: +1 up, -1 down
ITEMS = ["EXPLORE", "PATROL", "MANUAL", "GO HOME", "TEACH HOME", "STOP"]
B_R1 = 7
MAN_V, MAN_W, MAN_V_FAST, MAN_W_FAST = 0.25, 2.0, 0.6, 3.5   # as the firmware's L1 drive
MAN_GUARD = 0.20        # m from the centre: forward (or back) held off when something is this close
MAN_HALF = 0.14         # m: corridor half width the guard looks along
JOY_STALE_S = 0.3       # no /joy this long: send nothing (the firmware stops after 0.5 s)
BAG_TOPICS = ["/scan", "/odom", "/odom_raw", "/imu", "/imu_cal", "/tf", "/tf_static", "/battery",
              "/battery_guard", "/power", "/joy", "/rover_mode", "/map"]
BAG_SPLIT_S = 120
MENU_TIMEOUT_S = 30.0                                    # an open menu nobody touches closes
NOTE_S = 6.0


class Modes:
    def __init__(self, node) -> None:
        self.node = node
        self.pub = node.create_publisher(String, "/rover_menu", 10)
        self.open = False
        self.sel = 0
        self.touched = 0.0
        self.child: subprocess.Popen | None = None
        self.child_label: str | None = None
        self.slam: subprocess.Popen | None = None
        self.note, self.note_t = "", 0.0
        self.photo_dir: Path | None = None
        self.prev_buttons: list[int] = []
        self.prev_dpad = 0.0
        self.manual = False
        self.joy: Joy | None = None
        self.joy_t = 0.0
        self.scan: LaserScan | None = None
        self.bag: subprocess.Popen | None = None
        self.bag_dir: Path | None = None
        self.offload_t = 0.0
        self.cmd = node.create_publisher(Twist, "/cmd_vel", 10)
        self.mode_pub = node.create_publisher(String, "/rover_mode", 10)
        node.create_subscription(Joy, "/joy", self.on_joy, qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        node.create_subscription(String, "/rover_cmd", self.on_cmd, 10)
        node.create_timer(0.2, self.tick)
        node.create_timer(0.05, self.drive)

    def on_cmd(self, msg: String) -> None:
        """From the iPad page (onboard/web): 'run <ITEM>' or 'stop'."""
        words = msg.data.strip().upper().split(maxsplit=1)
        if words[:1] == ["STOP"]:
            self.stop("stopped from the page")
        elif words[:1] == ["RUN"] and len(words) == 2 and words[1] in ITEMS:
            self.run(words[1])
        self.publish()

    # -- manual -----------------------------------------------------------------------------
    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg

    def clear(self, back: bool) -> float:
        """Distance to the nearest scan point in a body-wide corridor ahead (or behind)."""
        s = self.scan
        if s is None:
            return 0.0
        best = math.inf
        for i, r in enumerate(s.ranges):
            if not (s.range_min < r < s.range_max):
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = r * math.cos(a) - 0.028, r * math.sin(a)
            along = -x if back else x
            if along > 0 and abs(y) < MAN_HALF:
                best = min(best, along)
        return best

    def drive(self) -> None:
        if not self.manual:
            return
        j = self.joy
        if j is None or time.monotonic() - self.joy_t > JOY_STALE_S:
            return                                       # firmware stops the wheels by itself
        if len(j.buttons) > B_L1 and j.buttons[B_L1]:
            return                                       # the firmware's own L1 drive has it
        dz = lambda v: 0.0 if abs(v) < 0.10 else (v - math.copysign(0.10, v)) / 0.90
        fast = len(j.buttons) > B_R1 and j.buttons[B_R1]
        v = dz(j.axes[1]) * (MAN_V_FAST if fast else MAN_V)
        w = -dz(j.axes[0]) * (MAN_W_FAST if fast else MAN_W)         # stick right (+x) = turn right (-z)
        if v > 0 and self.clear(False) < MAN_GUARD or v < 0 and self.clear(True) < MAN_GUARD:
            v = 0.0
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    # -- gamepad ----------------------------------------------------------------------------
    def on_joy(self, msg: Joy) -> None:
        self.joy, self.joy_t = msg, time.monotonic()
        b = list(msg.buttons)
        pressed = lambda i: len(b) > i and b[i] and not (len(self.prev_buttons) > i and self.prev_buttons[i])
        dpad = msg.axes[AX_DPAD_Y] if len(msg.axes) > AX_DPAD_Y else 0.0
        if len(b) > B_L1 and b[B_L1] and self.child is not None and not self.manual:
            self.stop("taken over by hand")
        if pressed(B_START):
            self.open = not self.open
            self.touched = time.monotonic()
        elif self.open and dpad != self.prev_dpad and dpad != 0.0:
            self.sel = (self.sel + (-1 if dpad > 0 else 1)) % len(ITEMS)
            self.touched = time.monotonic()
        elif self.open and pressed(B_CROSS):
            self.open = False
            self.run(ITEMS[self.sel])
        elif pressed(B_CIRCLE):
            if self.open:
                self.open = False
            elif self.child is not None or self.manual:
                self.stop("stopped")
        self.prev_buttons, self.prev_dpad = b, dpad
        self.publish()

    # -- modes ------------------------------------------------------------------------------
    def say(self, text: str) -> None:
        self.note, self.note_t = text, time.monotonic()
        print(text, flush=True)

    def spawn(self, args: list[str]) -> subprocess.Popen:
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        return subprocess.Popen(args, cwd=TOOLS, env=env, start_new_session=True)

    def slam_running(self) -> bool:
        return "slam_toolbox" in self.node.get_node_names()

    def run(self, item: str) -> None:
        if item == "STOP":
            self.stop("stopped")
            return
        if self.child is not None or self.manual:
            self.say(f"busy: {self.child_label or 'MANUAL'}")
            return
        if item == "MANUAL":
            self.manual = True
            self.say("manual: left stick drives, O stops")
            return
        if item == "GO HOME":
            cmd = [sys.executable, "home_route.py", "go"]
        elif item == "TEACH HOME":
            cmd = [sys.executable, "home_route.py", "teach"]
        else:                                                # EXPLORE, PATROL
            if not self.slam_running() and "amcl" not in self.node.get_node_names():
                self.slam = self.spawn(["ros2", "launch", "slam_toolbox", "online_async_launch.py",
                                        f"slam_params_file:={SLAM_PARAMS}", "use_sim_time:=false"])
                self.say("starting slam")
                time.sleep(15.0)
            self.photo_dir = Path.home() / f"lidarbot/data/photos_{time.strftime('%Y%m%d_%H%M')}"
            cmd = [sys.executable, "frontier_explore.py", "--minutes", "40", "--passes", "2",
                   "--photos", str(self.photo_dir)]
            if item == "PATROL":
                cmd = [sys.executable, "frontier_explore.py", "--patrol", "--minutes", "30",
                       "--photos", str(self.photo_dir)]
                self.bag_dir = Path.home() / f"lidarbot/data/bags/patrol_{time.strftime('%Y%m%d_%H%M')}"
                self.bag_dir.parent.mkdir(parents=True, exist_ok=True)
                self.bag = self.spawn(["ros2", "bag", "record", "-s", "mcap", "--compression-mode", "file",
                                       "--compression-format", "zstd", "-d", str(BAG_SPLIT_S),
                                       "-o", str(self.bag_dir), *BAG_TOPICS])
        self.child, self.child_label = self.spawn(cmd), item
        self.say(f"running {item}")

    def stop(self, why: str) -> None:
        if self.manual:
            self.manual = False
            self.cmd.publish(Twist())
            self.say(f"MANUAL: {why}")
        if self.child is None:
            return
        try:
            os.killpg(self.child.pid, signal.SIGINT)        # the tools stop the wheels in their finally
            self.child.wait(timeout=8)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        self.say(f"{self.child_label}: {why}")
        self.finished(self.child_label)
        self.child, self.child_label = None, None

    def offload_bag(self, final: bool) -> None:
        """Move finished (compressed) bag files to courage; everything once the recorder is closed."""
        if not self.bag_dir or not self.bag_dir.exists():
            return
        pick = "" if final else "--include='*.zstd' --exclude='*'"
        tail = f" && find {self.bag_dir} -type d -empty -delete" if final else ""
        subprocess.Popen(["bash", "-c", f"rsync -a --remove-source-files {pick} {self.bag_dir} "
                          f"courage-offload:bags/{tail}"])

    def finished(self, label: str | None) -> None:
        if self.bag is not None:
            try:
                os.killpg(self.bag.pid, signal.SIGINT)
                self.bag.wait(timeout=20)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
            self.bag = None
            self.offload_bag(final=True)
            self.say(f"sensor log moved: {self.bag_dir.name}")
        if label == "PATROL" and self.photo_dir:
            subprocess.Popen(["bash", "-c", f"rsync -a --remove-source-files {self.photo_dir} courage-offload:photos/ "
                              f"&& find {self.photo_dir} -type d -empty -delete"])
        if label == "EXPLORE":
            stamp = time.strftime("%Y-%m-%d_%H%M")
            out = MAPS / f"auto_{stamp}"
            subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(out),
                            "--free", "0.196", "--occ", "0.65"], timeout=60, capture_output=True)
            subprocess.run(["ros2", "service", "call", "/slam_toolbox/serialize_map",
                            "slam_toolbox/srv/SerializePoseGraph", f"{{filename: {out}}}"],
                           timeout=60, capture_output=True)
            move = (f"rsync -a --remove-source-files {self.photo_dir} courage-offload:photos/ && "
                    f"find {self.photo_dir} -type d -empty -delete" if self.photo_dir else "true")
            subprocess.Popen(["bash", "-c", f"rsync -a {MAPS}/ courage-offload:maps/; {move}"])
            self.say(f"map saved: {out.name}")

    def tick(self) -> None:
        if self.child is not None and self.child.poll() is not None:
            label, rc = self.child_label, self.child.returncode
            self.child, self.child_label = None, None
            self.say(f"{label}: {'done' if rc == 0 else 'failed'}")
            self.finished(label)
        if self.open and time.monotonic() - self.touched > MENU_TIMEOUT_S:
            self.open = False
        if self.bag is not None and time.monotonic() - self.offload_t > BAG_SPLIT_S:
            self.offload_t = time.monotonic()
            self.offload_bag(final=False)
        if self.manual:
            self.mode_pub.publish(String(data="MANUAL"))
        self.publish()

    def publish(self) -> None:
        note = self.note if time.monotonic() - self.note_t < NOTE_S else ""
        self.pub.publish(String(data=json.dumps({"open": self.open, "items": ITEMS, "sel": self.sel,
                                                 "running": self.child_label or ("MANUAL" if self.manual else None),
                                                 "note": note})))

    def shutdown(self) -> None:
        self.stop("shutting down")
        if self.slam is not None and self.slam.poll() is None:
            os.killpg(self.slam.pid, signal.SIGINT)


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("rover_modes")
    modes = Modes(node)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    print("mode manager: START opens the menu", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        modes.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
