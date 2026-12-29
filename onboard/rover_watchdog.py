#!/usr/bin/env python3
"""Watchdog for the rover's ROS links: records what it sees, then restarts what stopped.

Two failures seen on 2026-12-20 that nothing recovered from:
  1. The board dropped its micro-ROS session and didn't reconnect (3 minutes silent, still on USB).
     A forced drop (agent paused 3 s) reconnected within a second, so this is something else.
  2. After the stack restart that brought the board back, the battery watch and the display kept
     running but received nothing until they were restarted. Plain stack restarts don't do this
     (tested: listeners recover in ~20 s), so it's tied to failure 1.
Cause of 1, found 2026-12-22: the firmware only pinged the agent, and the agent answers pings even
for a client whose session it has lost (it restarted, or dropped it), so the board kept "ROS OK"
on its screen and never set its session up again. The firmware now checks the session itself (a
time sync every second, re-created after 3 failures) and recovers in a few seconds without a reset,
odometry intact. What's below is the fallback for anything else, and it keeps the evidence
(watchdog.log):

  board silent BOARD_SILENT_S, its USB serial still there   -> restart rover-stack
  a consumer hears nothing CONSUMER_STALE_S while its topic flows here -> restart that service

It also checks the gyro, GYRO_SAMPLE_S out of every GYRO_SAMPLE_EVERY_S: with the wheels still
(/odom_raw) for GYRO_WINDOW_S, /imu's yaw rate should average under GYRO_DRIFT_DPS. A bad bias (rover moved during the board's start-up
calibration) made the yaw run away at 4 deg/s on 2026-12-22; the firmware now re-learns the bias
whenever it's parked (firmware gyro_zupt.c), so a warning here means that isn't working (bias off
by more than its 8 deg/s limit, or the IMU never steady). It only logs: power cycle the rover with
it standing still to fix.

Consumers prove they hear by touching HEARTBEAT_DIR/<service> (battery_watch.py, compass.py). Not
before the stack (or the consumer) has been up GRACE_S: Nav2's start is slow. At most MAX_RESTARTS
per target in WINDOW_S, then it only logs. With the board off USB (switched off, 5 V blocked)
it does nothing: that's the battery watch's call. Restarting the stack restarts this service too
(PartOf), after the log is written.

    python3 rover_watchdog.py              # as the rover-watchdog service runs it
    python3 rover_watchdog.py --dry-run    # log what it would do, restart nothing
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from dataclasses import dataclass

GRACE_S = 120.0
BOARD_SILENT_S = 20.0
CONSUMER_STALE_S = 15.0
FRESH_S = 2.0                      # a topic heard this recently is flowing
MAX_RESTARTS = 3
WINDOW_S = 1800.0
CHECK_EVERY_S = 2.0
GYRO_DRIFT_DPS = 0.5               # |mean /imu yaw rate| while parked above this: drifting
GYRO_WINDOW_S = 15.0               # parked this long before judging (firmware re-learns in ~10 s)
GYRO_SETTLE_S = 2.0                # ignore the first seconds after the wheels stop
GYRO_RELOG_S = 600.0               # still drifting: log again at most this often
GYRO_SAMPLE_EVERY_S = 300.0        # listen to /imu and /odom_raw only this often...
GYRO_SAMPLE_S = 20.0               # ...for this long: always-on, they cost the Pi ~25% of a core
WHEELS_STILL = (0.005, 0.02)       # /odom_raw |m/s|, |rad/s| below these: parked

STACK = "rover-stack"
BOARD_TOPIC = "/battery_guard"
CONSUMERS = {"battery-watch": "/battery_guard", "rover-display": "/imu_cal"}   # service -> topic it needs
BOARD_PORT = os.environ.get("BATTERY_WATCH_PORT", "/dev/ttyUSB0")
HEARTBEAT_DIR = "/dev/shm/rover-heard"
DATA = os.path.expanduser("~/lidarbot/data")
LOG = os.path.join(DATA, "watchdog.log")
HISTORY = os.path.join(DATA, "watchdog_restarts.json")


def heartbeat(service: str, _last=[0.0]) -> None:
    """For consumers: call on every message; touches HEARTBEAT_DIR/<service> at most once a second."""
    now = time.monotonic()
    if now - _last[0] < 1.0:
        return
    _last[0] = now
    try:
        os.makedirs(HEARTBEAT_DIR, mode=0o1777, exist_ok=True)
        path = os.path.join(HEARTBEAT_DIR, service)
        with open(path, "a"):
            os.utime(path)
    except OSError:
        pass                                   # never let the watchdog's file break a consumer


# --- decisions (pure, tested) ------------------------------------------------------------------

@dataclass(frozen=True)
class State:
    stack_up: float | None                     # seconds rover-stack has been active (None: not active)
    board_age: float                           # since this watchdog last heard the board
    port_present: bool
    topic_age: dict[str, float]                # since this watchdog last heard each consumer's topic
    consumer_up: dict[str, float | None]       # seconds each consumer service has been active
    consumer_age: dict[str, float]             # since each consumer last touched its heartbeat


def decide(s: State) -> list[tuple[str, str]]:
    """(service to restart, reason) pairs."""
    if s.stack_up is None or s.stack_up < GRACE_S:
        return []
    if s.board_age >= BOARD_SILENT_S:
        if s.port_present:
            return [(STACK, f"board silent {s.board_age:.0f} s, still on USB")]
        return []                              # switched off: the battery watch decides
    out = []
    for svc, topic in CONSUMERS.items():
        up = s.consumer_up.get(svc)
        if up is None or up < GRACE_S or s.topic_age.get(topic, 1e9) > FRESH_S:
            continue                           # not running, just started, or its data isn't here either
        age = s.consumer_age.get(svc, up)
        if age >= CONSUMER_STALE_S:
            out.append((svc, f"{svc} heard nothing for {age:.0f} s while {topic} flows"))
    return out


class GyroWatch:
    """Mean /imu yaw rate over the current parked spell; check() returns a warning once per spell."""

    def __init__(self) -> None:
        self.still_since: float | None = None
        self.sum = 0.0
        self.n = 0
        self.last_report = -1e18

    def wheels(self, now: float, v: float, w: float) -> None:
        still = abs(v) < WHEELS_STILL[0] and abs(w) < WHEELS_STILL[1]
        if not still:
            self.still_since = None
        elif self.still_since is None:
            self.still_since, self.sum, self.n = now, 0.0, 0

    def gyro(self, now: float, wz_rad: float) -> None:
        if self.still_since is not None and now - self.still_since >= GYRO_SETTLE_S:
            self.sum += wz_rad
            self.n += 1

    def check(self, now: float) -> str | None:
        if self.still_since is None or now - self.still_since < GYRO_WINDOW_S or self.n < 50:
            return None
        mean = math.degrees(self.sum / self.n)
        if abs(mean) <= GYRO_DRIFT_DPS or now - self.last_report < GYRO_RELOG_S:
            return None
        self.last_report = now
        return (f"gyro reads {mean:+.2f} deg/s with the wheels still for {now - self.still_since:.0f} s "
                f"(heading drifts; power cycle the rover standing still)")


def allowed(history: list[tuple[float, str]], target: str, now: float) -> bool:
    return sum(1 for t, x in history if x == target and now - t < WINDOW_S) < MAX_RESTARTS


# --- system queries ----------------------------------------------------------------------------

def active_for(service: str) -> float | None:
    r = subprocess.run(["systemctl", "show", "-p", "ActiveState", "-p", "ActiveEnterTimestampMonotonic",
                        service], capture_output=True, text=True, check=False)
    props = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
    if props.get("ActiveState") != "active":
        return None
    usec = int(props.get("ActiveEnterTimestampMonotonic", "0") or 0)
    return time.monotonic() - usec / 1e6 if usec else None


def heartbeat_age(service: str, fallback: float) -> float:
    try:
        return time.time() - os.stat(os.path.join(HEARTBEAT_DIR, service)).st_mtime
    except OSError:
        return fallback


def sh(cmd: list[str], timeout: float = 5.0) -> list[str]:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
        return (r.stdout + r.stderr).splitlines()
    except (OSError, subprocess.TimeoutExpired) as e:
        return [f"({' '.join(cmd[:2])} failed: {e})"]


def evidence(node, s: State, reason: str) -> list[str]:
    lines = [f"  reason: {reason}",
             f"  stack up {s.stack_up:.0f} s; board last heard {s.board_age:.1f} s ago; {BOARD_PORT} "
             f"{'present' if s.port_present else 'gone'}",
             "  topics here: " + ", ".join(f"{t} {a:.1f} s" for t, a in s.topic_age.items()),
             "  consumers: " + ", ".join(f"{c} up {s.consumer_up.get(c) or 0:.0f} s, heard {s.consumer_age.get(c, -1):.1f} s"
                                         for c in CONSUMERS)]
    for topic in sorted(set(CONSUMERS.values()) | {BOARD_TOPIC}):
        try:
            pubs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_publishers_info_by_topic(topic)]
            subs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}" for i in node.get_subscriptions_info_by_topic(topic)]
            lines.append(f"  graph {topic}: publishers {pubs}; subscribers {subs}")
        except Exception as e:                 # noqa: BLE001 - evidence must not stop the fix
            lines.append(f"  graph {topic}: ({e})")
    pid = (sh(["pgrep", "-x", "micro_ros_agent"]) or [""])[0]
    if pid.isdigit():
        lines += [f"  agent: {' '.join(sh(['ps', '-o', 'pid=,stat=,ni=,pcpu=,etime=,nlwp=', '-p', pid]))}"]
        try:
            lines.append(f"  agent wchan: {open(f'/proc/{pid}/wchan').read()}")
            tty = [os.readlink(f"/proc/{pid}/fd/{fd}") for fd in os.listdir(f"/proc/{pid}/fd")]
            lines.append(f"  agent ttys: {[t for t in tty if 'tty' in t]}")
        except OSError as e:
            lines.append(f"  agent /proc: {e}")
    else:
        lines.append("  agent: not running")
    lines.append(f"  load {open('/proc/loadavg').read().strip()}; "
                 + " ".join(l for l in sh(["free", "-m"]) if l.startswith("Mem")))
    for name, cmd in (("stack, watch, display", ["journalctl", "-q", "--no-pager", "-o", "short-precise",
                                                 "--since", "-90s", "-u", STACK, "-u", "battery-watch",
                                                 "-u", "rover-display"]),
                      ("kernel", ["journalctl", "-q", "--no-pager", "-o", "short-precise", "--since", "-90s", "-k"])):
        got = [l for l in sh(cmd, 10) if "component_container" not in l][-60:]
        lines.append(f"  -- {name}, last 90 s --")
        lines += [f"  {l}" for l in (got or ["(nothing)"])]
    return lines


def write_log(header: str, lines: list[str]) -> None:
    os.makedirs(DATA, exist_ok=True)
    with open(LOG, "a") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S %Z')} {header}\n" + "".join(f"{l}\n" for l in lines))
        f.flush()
        os.fsync(f.fileno())


def load_history() -> list[tuple[float, str]]:
    try:
        return [(float(t), str(x)) for t, x in json.load(open(HISTORY))]
    except (OSError, ValueError, TypeError):
        return []


def save_history(h: list[tuple[float, str]]) -> None:
    now = time.time()
    json.dump([[t, x] for t, x in h if now - t < WINDOW_S], open(HISTORY, "w"))


# --- main loop ---------------------------------------------------------------------------------

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true", help="log, restart nothing")
    args = ap.parse_args()

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    rclpy.init()
    node = rclpy.create_node("rover_watchdog")
    started = time.monotonic()
    heard = {t: started for t in set(CONSUMERS.values()) | {BOARD_TOPIC}}   # start counts as heard
    subscribed: set[str] = set()
    acted: set[str] = set()                    # logged "limit reached" once per target

    def subscribe_new():
        types = dict(node.get_topic_names_and_types())
        for t in heard:
            if t not in subscribed and t in types:
                node.create_subscription(get_message(types[t][0]), t,
                                         lambda _m, t=t: heard.__setitem__(t, time.monotonic()),
                                         qos_profile_sensor_data)
                subscribed.add(t)

    def check():
        subscribe_new()
        now = time.monotonic()
        ups = {c: active_for(c) for c in CONSUMERS}
        s = State(stack_up=active_for(STACK), board_age=now - heard[BOARD_TOPIC],
                  port_present=os.path.exists(BOARD_PORT),
                  topic_age={t: now - heard[t] for t in heard},
                  consumer_up=ups, consumer_age={c: heartbeat_age(c, ups[c] or 0.0) for c in CONSUMERS})
        actions = decide(s)
        if not actions:
            return
        history = load_history()
        for target, reason in actions:
            if not allowed(history, target, time.time()):
                if target not in acted:
                    write_log(f"{target}: {reason}; restart limit reached ({MAX_RESTARTS} in "
                              f"{WINDOW_S / 60:.0f} min), only logging", evidence(node, s, reason))
                    print(f"{reason}: restart limit reached", flush=True)
                    acted.add(target)
                continue
            write_log(f"{target}: restarting{' (dry run)' if args.dry_run else ''}", evidence(node, s, reason))
            print(f"{reason}: restarting {target}", flush=True)
            history.append((time.time(), target))
            save_history(history)
            if not args.dry_run:
                subprocess.run(["sudo", "-n", "/usr/bin/systemctl", "restart", "--no-block", f"{target}.service"],
                               check=False)
            if target == STACK:
                break                          # restarts everything else (PartOf), us included

    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    gyro = {"gw": GyroWatch(), "subs": [], "until": 0.0}

    def gyro_tick():
        now = time.monotonic()
        if not gyro["subs"]:
            if now >= gyro["until"]:                                # start a sample
                gw = gyro["gw"] = GyroWatch()
                gw.last_report = gyro.get("last_report", -1e18)
                gyro["subs"] = [
                    node.create_subscription(Odometry, "/odom_raw",
                                             lambda m: gw.wheels(time.monotonic(), m.twist.twist.linear.x,
                                                                 m.twist.twist.angular.z), qos_profile_sensor_data),
                    node.create_subscription(Imu, "/imu", lambda m: gw.gyro(time.monotonic(), m.angular_velocity.z),
                                             qos_profile_sensor_data)]
                gyro["until"] = now + GYRO_SAMPLE_S
            return
        if now < gyro["until"]:
            return
        for sub in gyro["subs"]:                                    # end of the sample
            node.destroy_subscription(sub)
        gyro["subs"] = []
        gyro["until"] = now + GYRO_SAMPLE_EVERY_S - GYRO_SAMPLE_S
        warn = gyro["gw"].check(now)
        gyro["last_report"] = gyro["gw"].last_report
        if warn:
            write_log(f"gyro: {warn}", [f"  samples {gyro['gw'].n}; wheels still threshold {WHEELS_STILL}"])
            print(warn, flush=True)

    node.create_timer(CHECK_EVERY_S, check)
    node.create_timer(1.0, gyro_tick)
    print(f"watching {BOARD_TOPIC} and " + ", ".join(f"{c} ({t})" for c, t in CONSUMERS.items())
          + (" (dry run)" if args.dry_run else ""), flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
