#!/usr/bin/env python3
"""Halt the Orange Pi when the rover's battery guard reports CRITICAL.

Reads the rover board's serial log on /dev/ttyUSB0 (standard library only, no pyserial):
  - the status line every 10 s:  "11.87V -0.42A | ROS OK 5.0W | wifi ..."  (or "| BATT LOW |" ...)
  - state changes:               "battery LOW -> CRITICAL (10.05 V at 0.30 A, 10.15 V resting)"
At CRITICAL the firmware has already stopped the wheels and lidar. If it stays critical for
HALT_AFTER_S (a charger plugged in clears it), this halts the Pi so its SD card isn't cut mid-write
when the pack or the backup battery runs out.

With micro-ROS on the USB link (firmware "transport serial") the agent owns the port and the
firmware's logs are off: --source ros reads /battery_guard (the guard's state, 0-3) and /power
instead (ROS 2 environment needed: domain 77).

Raw serial lines are never logged or stored: the boot log can hold network settings.
Runs as the ROS user (systemd unit: battery-watch.service). --dry-run logs instead of halting.
"""
import argparse
import fcntl
import os
import re
import subprocess
import sys
import termios
import time
from dataclasses import dataclass

PORT = "/dev/ttyUSB0"
BAUD = termios.B115200
HALT_AFTER_S = 60.0     # critical this long (6 status lines) before halting
STALE_S = 30.0          # a reading older than this doesn't count towards the halt
SUMMARY_EVERY_S = 300.0
NO_PACK_V = 6.0         # matches BATT_NO_PACK_V in the firmware

STATUS_RE = re.compile(r"(\d+\.\d+)V(?: (-?\d+\.\d+)A)? \| (BATT CRITICAL|BATT LOW|ROS OK|AGENT|WIFI)")
CHANGE_RE = re.compile(r"battery (?:NO PACK|OK|LOW|CRITICAL) -> (NO PACK|OK|LOW|CRITICAL) \((\d+\.\d+) V at (-?\d+\.\d+) A")


@dataclass(frozen=True)
class Reading:
    state: str          # "NO PACK", "OK", "LOW" or "CRITICAL"
    volts: float
    amps: float | None


def parse(line: str) -> Reading | None:
    m = CHANGE_RE.search(line)
    if m:
        return Reading(m.group(1), float(m.group(2)), float(m.group(3)))
    m = STATUS_RE.search(line)
    if not m:
        return None
    volts = float(m.group(1))
    amps = float(m.group(2)) if m.group(2) else None
    tag = m.group(3)
    if tag == "BATT CRITICAL":
        state = "CRITICAL"
    elif tag == "BATT LOW":
        state = "LOW"
    else:
        state = "NO PACK" if volts < NO_PACK_V else "OK"
    return Reading(state, volts, amps)


@dataclass(frozen=True)
class Watch:
    state: str = "UNKNOWN"
    critical_since: float | None = None
    last_seen: float | None = None


def step(w: Watch, r: Reading, now: float) -> Watch:
    """New watch state after a reading. Critical time only counts while readings keep coming."""
    if r.state != "CRITICAL":
        return Watch(r.state, None, now)
    fresh = w.last_seen is not None and now - w.last_seen <= STALE_S
    since = w.critical_since if (w.critical_since is not None and fresh) else now
    return Watch(r.state, since, now)


SWITCH_HALT_S = 30.0    # main switch off this long before halting (ROS source only)
RAIL_OFF_V = 6.0        # /rail_voltage below this: switch off (RAIL_OFF_V in the firmware)


@dataclass(frozen=True)
class Rail:
    off_since: float | None = None
    last_seen: float | None = None


def rail_step(r: Rail, volts: float, now: float) -> Rail:
    """The Pi runs from the pack, not the switched rail: switching the rover off leaves it on."""
    if not volts < RAIL_OFF_V:
        return Rail(None, now)
    fresh = r.last_seen is not None and now - r.last_seen <= STALE_S
    return Rail(r.off_since if (r.off_since is not None and fresh) else now, now)


def rail_should_halt(r: Rail, now: float) -> bool:
    return (r.off_since is not None and r.last_seen is not None
            and now - r.last_seen <= STALE_S and now - r.off_since >= SWITCH_HALT_S)


SILENT_HALT_S = 30.0    # rover board silent this long (switched off, USB 5 V blocked) before halting
SILENT_ON_USB_HALT_S = 600.0   # silent this long with its USB serial still there: halt anyway
BOARD_PORT = os.environ.get("BATTERY_WATCH_PORT", "/dev/ttyUSB0")   # the board's CP2102


def rover_gone(last_seen: float | None, now: float, stack_running: bool, port_present: bool = False) -> bool:
    """With the cable's 5 V blocked, switching off powers the board down: its topics stop and its
    USB serial (CP2102) disappears. Silence with the port still there is a dropped micro-ROS
    session instead (the firmware gives up on the agent after 0.3 s without an answer, which
    happens while Nav2 starts and loads the CPU), and the board reconnects by itself: only halt
    for that after SILENT_ON_USB_HALT_S, in case the board has hung.
    Only while the stack runs: stopping it (to flash the board) also silences the topics."""
    if not stack_running or last_seen is None:
        return False
    return now - last_seen >= (SILENT_ON_USB_HALT_S if port_present else SILENT_HALT_S)


def board_port_present() -> bool:
    return os.path.exists(BOARD_PORT)


def stack_running() -> bool:
    r = subprocess.run(["systemctl", "is-active", "--quiet", "rover-stack"], check=False)
    return r.returncode == 0


def should_halt(w: Watch, now: float) -> bool:
    return (w.critical_since is not None and w.last_seen is not None
            and now - w.last_seen <= STALE_S and now - w.critical_since >= HALT_AFTER_S)


def open_port(path: str) -> int:
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0                                   # iflag: raw
    attrs[1] = 0                                   # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # no HUPCL: closing doesn't toggle DTR
    attrs[3] = 0                                   # lflag: no echo, no canonical mode
    attrs[4] = attrs[5] = BAUD
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 10                   # read returns after 1 s of silence
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    fcntl.fcntl(fd, fcntl.F_SETFL, 0)
    return fd


def log(msg: str) -> None:
    print(msg, flush=True)                         # journald adds the timestamp


def describe(r: Reading) -> str:
    amps = f" {r.amps:.2f} A" if r.amps is not None else ""
    return f"{r.state} {r.volts:.2f} V{amps}"


def run(port: str, dry_run: bool) -> None:
    w = Watch()
    last_summary = 0.0
    while True:
        try:
            fd = open_port(port)
        except OSError as e:
            log(f"cannot open {port}: {e.strerror}; retrying in 10 s")
            time.sleep(10)
            continue
        log(f"watching {port}")
        buf = b""
        try:
            while True:
                chunk = os.read(fd, 512)
                now = time.monotonic()
                buf += chunk
                *lines, buf = buf.split(b"\n")
                buf = buf[-1024:]
                for raw in lines:
                    r = parse(raw.decode("ascii", "replace"))
                    if r is None:
                        continue
                    before = w.state
                    w = step(w, r, now)
                    if w.state != before or now - last_summary >= SUMMARY_EVERY_S:
                        log(f"battery {describe(r)}" + (f" (was {before})" if w.state != before else ""))
                        last_summary = now
                if should_halt(w, now):
                    if halt(dry_run):
                        return
                    w = Watch()
        except OSError as e:
            log(f"{port} lost: {e.strerror}; reopening")
            time.sleep(2)
        finally:
            try:
                os.close(fd)
            except OSError:
                pass


GUARD_STATES = {0: "NO PACK", 1: "OK", 2: "LOW", 3: "CRITICAL"}   # batt_state_t in the firmware


def guard_reading(state: int, volts: float, amps: float | None) -> Reading | None:
    name = GUARD_STATES.get(state)
    return Reading(name, volts, amps) if name else None


HALT_LOG = os.environ.get("BATTERY_WATCH_HALT_LOG", os.path.expanduser("~/lidarbot/data/halts.log"))

HEARTBEAT = "/dev/shm/rover-heard/battery-watch"      # rover_watchdog.py checks we still hear (touched <= 1/s)


def heartbeat(_last=[0.0]) -> None:
    now = time.monotonic()
    if now - _last[0] < 1.0:
        return
    _last[0] = now
    try:
        os.makedirs(os.path.dirname(HEARTBEAT), mode=0o1777, exist_ok=True)
        with open(HEARTBEAT, "a"):
            os.utime(HEARTBEAT)
    except OSError:
        pass



SNAPSHOT_S = 90         # seconds of logs saved with each halt
SNAPSHOT_LINES = 80     # per source, newest kept
SNAPSHOT_SKIP = ("w1_master_driver", "w1_bus_master")   # a floating one-wire pin floods the kernel log


def snapshot() -> list[str]:
    """The last SNAPSHOT_S seconds of the stack's, the watch's and the kernel's logs, so a halt says
    whether the board reset, the USB link dropped or the agent stalled. Reading the system journal
    as the ROS user needs SupplementaryGroups=systemd-journal (battery-watch.service)."""
    since = f"-{SNAPSHOT_S}s"
    sources = (
        ("stack + watch", ["journalctl", "-q", "--no-pager", "-o", "short-precise", "--since", since,
                           "-u", "rover-stack", "-u", "battery-watch"]),
        ("kernel", ["journalctl", "-q", "--no-pager", "-o", "short-precise", "--since", since, "-k"]),
    )
    out = []
    for name, cmd in sources:
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=5, check=False)
            lines = [ln for ln in r.stdout.splitlines() if not any(k in ln for k in SNAPSHOT_SKIP)]
            if r.returncode != 0 and not lines:
                lines = [f"(unreadable: {r.stderr.strip().splitlines()[-1] if r.stderr.strip() else r.returncode})"]
        except (OSError, subprocess.TimeoutExpired) as e:
            lines = [f"(failed: {e})"]
        out.append(f"  -- {name}, last {SNAPSHOT_S} s --")
        out += [f"  {ln}" for ln in (lines[-SNAPSHOT_LINES:] or ["(nothing)"])]
    return out


def record_halt(why: str, dry_run: bool, context: str = "") -> None:
    """The journal lives in RAM on this image, so a halt's reason would be gone after the reboot.
    The halt line stays first and on one line (easy to grep); context and logs follow, indented."""
    try:
        detail = ([f"  {context}"] if context else []) + snapshot()
    except Exception as e:                         # never let the snapshot stop a halt
        detail = [f"  (snapshot failed: {e})"]
    try:
        with open(HALT_LOG, "a") as f:
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S %Z')} {why}{' (dry run)' if dry_run else ''}\n")
            f.write("".join(f"{ln}\n" for ln in detail))
            f.flush()
            os.fsync(f.fileno())
    except OSError as e:
        log(f"could not write {HALT_LOG}: {e.strerror}")


def halt(dry_run: bool, why: str = f"battery critical for {HALT_AFTER_S:.0f} s", context: str = "") -> bool:
    log(f"{why}: halting" + (f" ({context})" if context else ""))
    record_halt(why, dry_run, context)
    if dry_run:
        return False
    # The service runs as the ROS user (DDS between root and user processes didn't connect), with a
    # sudoers rule for exactly this command: onboard/battery-watch.sudoers.
    cmd = ["systemctl", "halt"] if os.geteuid() == 0 else ["sudo", "-n", "/usr/bin/systemctl", "halt"]
    subprocess.run(cmd, check=False)
    return True


def run_ros(dry_run: bool) -> None:
    import rclpy                                   # only this mode needs ROS
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Float32, UInt8

    rclpy.init()
    node = rclpy.create_node("battery_watch")
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)   # the firmware's
    state = {"watch": Watch(), "rail": Rail(), "volts": 0.0, "amps": None, "summary": 0.0, "done": False,
             "heard": None, "rail_v": None, "rail_t": None,
             "silent_logged": False}

    def context(now: float) -> str:
        ago = lambda t: "never" if t is None else f"{now - t:.1f} s ago"
        rail = "never" if state["rail_v"] is None else f"{state['rail_v']:.2f} V {ago(state['rail_t'])}"
        amps = "?" if state["amps"] is None else f"{state['amps']:.2f} A"
        return (f"last /battery_guard {ago(state['heard'])}; last /rail_voltage {rail}; "
                f"pack {state['volts']:.2f} V {amps} ({state['watch'].state})")

    def on_rail(msg: Float32) -> None:
        state["rail_v"], state["rail_t"] = msg.data, time.monotonic()
        before = state["rail"].off_since is not None
        state["rail"] = rail_step(state["rail"], msg.data, time.monotonic())
        after = state["rail"].off_since is not None
        if after != before:
            log(f"main switch {'off' if after else 'on'} (rail {msg.data:.2f} V)")

    def on_power(msg: BatteryState) -> None:
        state["volts"], state["amps"] = msg.voltage, -msg.current     # BatteryState: negative out

    def on_guard(msg: UInt8) -> None:
        heartbeat()
        if state["silent_logged"]:
            log(f"rover board back after {time.monotonic() - state['heard']:.0f} s silent")
            state["silent_logged"] = False
        state["heard"] = time.monotonic()
        r = guard_reading(msg.data, state["volts"], state["amps"])
        if r is None:
            return
        now = time.monotonic()
        before = state["watch"].state
        state["watch"] = step(state["watch"], r, now)
        if state["watch"].state != before or now - state["summary"] >= SUMMARY_EVERY_S:
            log(f"battery {describe(r)}" + (f" (was {before})" if state["watch"].state != before else ""))
            state["summary"] = now

    def check() -> None:
        now = time.monotonic()
        if should_halt(state["watch"], now):
            state["done"] = halt(dry_run, context=context(now))
            state["watch"] = Watch()
        elif rail_should_halt(state["rail"], now):
            state["done"] = halt(dry_run, f"main switch off for {SWITCH_HALT_S:.0f} s", context(now))
            state["rail"] = Rail()
        elif state["heard"] is not None and now - state["heard"] >= SILENT_HALT_S and stack_running():
            on_usb = board_port_present()
            if rover_gone(state["heard"], now, True, on_usb):
                gone = now - state["heard"]
                why = (f"rover board silent for {gone:.0f} s, still on USB" if on_usb
                       else f"rover board silent for {SILENT_HALT_S:.0f} s and off USB")
                state["done"] = halt(dry_run, why, context(now))
                state["heard"] = None
            elif not state["silent_logged"]:
                log(f"rover board silent for {now - state['heard']:.0f} s but {BOARD_PORT} is still there: "
                    f"a dropped micro-ROS session, not switched off; waiting (halt after {SILENT_ON_USB_HALT_S:.0f} s)")
                state["silent_logged"] = True

    node.create_subscription(BatteryState, "/power", on_power, qos)
    node.create_subscription(UInt8, "/battery_guard", on_guard, qos)
    node.create_subscription(Float32, "/rail_voltage", on_rail, qos)
    node.create_timer(1.0, check)
    log("watching /battery_guard and /rail_voltage")
    try:
        while rclpy.ok() and not state["done"]:
            rclpy.spin_once(node, timeout_sec=1.0)
    except (KeyboardInterrupt, ExternalShutdownException):
        log("stopped")                             # systemctl stop or Ctrl-C
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--source", choices=["serial", "ros"], default="serial",
                    help="serial: the firmware's log on --port; ros: /battery_guard (micro-ROS on USB)")
    ap.add_argument("--port", default=PORT)
    ap.add_argument("--dry-run", action="store_true", help="log the halt instead of doing it")
    args = ap.parse_args()
    if args.source == "ros":
        run_ros(args.dry_run)
    else:
        run(args.port, args.dry_run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
