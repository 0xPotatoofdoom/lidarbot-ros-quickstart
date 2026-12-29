#!/usr/bin/env python3
"""Compass and the rover's mode on its GC9A01 round display.

The dial turns so the rover's heading sits under the marker at the top of the screen (the
screen's top faces the rover's front). Heading is clockwise from the IMU's yaw zero: with no
magnetometer that is wherever the rover pointed when the board started, not north; set
--offset to line it up. Reads /imu_cal (the calibrated IMU; --topic /imu for the raw one).

Under the heading, a label says what the rover is doing, first match wins:
  NO BOARD   nothing on /battery_guard for BOARD_STALE_S (base board silent)
  MANUAL     L1 held on the gamepad (/joy): the firmware is driving from the pad
  <tool>     a tool announcing itself on /rover_mode (tools/rover_mode.py), e.g. EXPLORING, CLEANING
  MAPPING    slam_toolbox is running
  NAV        Nav2 is up (bt_navigator)
  IDLE       none of these
plus BATT LOW / BATT CRIT above the heading from the battery guard.

  python3 compass.py                 # on the Pi, as the rover-display service runs it
  python3 compass.py --png out.png --heading 37 --mode EXPLORING   # one frame to a file, no display or ROS
  python3 compass.py --png menu.png --menu 1                        # the gamepad menu, item 1 selected

The gamepad menu (onboard/mode_manager.py, START to open) replaces the dial while it is open; a
short note from it ("running EXPLORE", "map saved: ...") shows under the mode for a few seconds.
"""
import json
import argparse
import math
import os
import signal
import sys
import time

from PIL import Image, ImageDraw, ImageFont

W = H = 240
C = (W - 1) / 2
FONT = os.environ.get("COMPASS_FONT", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")
STALE_S = 2.0           # no IMU this long: grey dial, "NO IMU"
REDRAW_DEG = 0.5        # redraw when the heading moves this much
REFRESH_S = 2.0         # and at least this often (staleness, clock)
BOARD_STALE_S = 3.0     # /battery_guard (5 Hz) silent this long: NO BOARD
MANUAL_HOLD_S = 1.0     # L1 seen within this: MANUAL
MENU_STALE_S = 1.5      # /rover_menu (5 Hz) older than this: treat the menu as closed
MODE_STALE_S = 3.0      # a tool's /rover_mode (1 Hz) older than this is over
GRAPH_EVERY_S = 2.0     # how often to look for slam_toolbox / Nav2 in the ROS graph
JOY_L1 = 6              # /joy button index (firmware gamepad.h order)

RED = (235, 50, 40)
WHITE = (245, 245, 245)
GREY = (110, 110, 110)
DIM = (70, 70, 70)
AMBER = (255, 176, 0)
BLUE = (60, 150, 255)
GREEN = (60, 200, 90)
MODE_COLOURS = {"NO BOARD": RED, "MANUAL": AMBER, "MAPPING": BLUE, "NAV": GREEN, "IDLE": GREY}
TOOL_COLOUR = (190, 110, 255)    # any mode a tool announces
CARDINALS = {0: "N", 90: "E", 180: "S", 270: "W"}
POINTS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]


HEARTBEAT = "/dev/shm/rover-heard/rover-display"      # rover_watchdog.py checks we still hear (touched <= 1/s)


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


def font(size):
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default()


def ring(live: bool) -> Image.Image:
    """The tick ring with north up; turned per frame."""
    img = Image.new("RGB", (W, H), (0, 0, 0))
    d = ImageDraw.Draw(img)
    for deg in range(0, 360, 5):
        a = math.radians(deg)
        major = deg % 30 == 0
        r0 = 101 if major else 109
        col = (RED if deg == 0 else WHITE) if live else GREY
        if not major:
            col = GREY if live else DIM
        x0, y0 = C + r0 * math.sin(a), C - r0 * math.cos(a)
        x1, y1 = C + 117 * math.sin(a), C - 117 * math.cos(a)
        d.line((x0, y0, x1, y1), fill=col, width=3 if major else 1)
    return img


class Face:
    def __init__(self):
        self.rings = {True: ring(True), False: ring(False)}
        self.f_head = font(46)
        self.f_card = font(24)
        self.f_num = font(13)
        self.f_small = font(16)
        self.f_mode = [font(n) for n in (15, 13, 11)]

    def mode_label(self, d: ImageDraw.ImageDraw, mode: str, batt: str | None) -> None:
        """A filled pill under the heading (kept inside the dial's labels), battery warning above."""
        col = MODE_COLOURS.get(mode, TOOL_COLOUR)
        for f in self.f_mode:                         # largest font that fits
            tw = d.textlength(mode, font=f)
            if tw + 14 <= 86:
                break
        w = min(86, tw + 14)
        y0, y1 = C + 44, C + 62
        d.rounded_rectangle((C - w / 2, y0, C + w / 2, y1), radius=9, fill=col)
        d.text((C, (y0 + y1) / 2), mode, font=f, fill=(0, 0, 0), anchor="mm")
        if batt:
            d.text((C, C - 44), batt, font=self.f_mode[1], fill=RED if "CRIT" in batt else AMBER, anchor="mm")

    def render(self, heading: float | None, live: bool, mode: str | None = None,
               batt: str | None = None) -> Image.Image:
        h = heading or 0.0
        img = self.rings[live].rotate(h, resample=Image.BICUBIC, center=(C, C), fillcolor=(0, 0, 0))
        d = ImageDraw.Draw(img)
        for deg in range(0, 360, 30):                     # labels stay upright, ride the dial
            a = math.radians(deg - h)
            if deg in CARDINALS:
                r, txt, f = 86, CARDINALS[deg], self.f_card
                col = (RED if deg == 0 else WHITE) if live else GREY
            else:
                r, txt, f = 89, str(deg // 10), self.f_num
                col = GREY if live else DIM
            d.text((C + r * math.sin(a), C - r * math.cos(a)), txt, font=f, fill=col, anchor="mm")
        # Fixed marker at the top: the rover's front.
        d.polygon([(C - 9, 0), (C + 9, 0), (C, 15)], fill=AMBER if live else GREY)
        if heading is None:
            d.text((C, C - 4), "---", font=self.f_head, fill=GREY, anchor="mm")
            d.text((C, C + 30), "NO IMU", font=self.f_small, fill=AMBER, anchor="mm")
        else:
            d.text((C + 6, C - 4), f"{round(h) % 360}°", font=self.f_head, fill=WHITE if live else GREY,
                   anchor="mm")
            d.text((C, C + 30), POINTS[int(((h % 360) + 22.5) // 45) % 8] if live else "NO IMU",
                   font=self.f_small, fill=AMBER, anchor="mm")
        if mode:
            self.mode_label(d, mode, batt)
        return img

    def render_menu(self, items: list[str], sel: int, running: str | None) -> Image.Image:
        """The gamepad menu: items down the middle of the round screen, the selection filled."""
        img = Image.new("RGB", (W, H), (0, 0, 0))
        d = ImageDraw.Draw(img)
        d.ellipse((2, 2, W - 3, H - 3), outline=AMBER, width=3)
        d.text((C, 26), "MENU", font=self.f_mode[1], fill=AMBER, anchor="mm")
        row = min(30, 150 / max(len(items), 1))
        top = C - (len(items) - 1) * row / 2 + 2
        for i, item in enumerate(items):
            y = top + i * row
            if i == sel:
                d.rounded_rectangle((C - 70, y - row / 2 + 1, C + 70, y + row / 2 - 1), radius=11, fill=AMBER)
            d.text((C, y), item, font=self.f_mode[0], fill=(0, 0, 0) if i == sel else WHITE, anchor="mm")
        foot = f"running {running}" if running else "X run   O close"
        d.text((C, H - 24), foot, font=self.f_mode[2], fill=GREY, anchor="mm")
        return img

    def note(self, img: Image.Image, text: str) -> Image.Image:
        if text:
            ImageDraw.Draw(img).text((C, C + 76), text[:22], font=self.f_mode[2], fill=WHITE, anchor="mm")
        return img


def yaw_deg(q) -> float:
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def run(args) -> int:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, Joy
    from std_msgs.msg import String, UInt8

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from gc9a01 import GC9A01

    lcd = GC9A01()
    face = Face()
    lcd.show(face.render(None, False))

    rclpy.init()
    node = rclpy.create_node("rover_display")
    st = {"heading": None, "t": None, "shown": None, "shown_live": None, "shown_at": 0.0, "shown_mode": None,
          "guard": None, "guard_t": None, "l1_t": None, "tool": None, "tool_t": None,
          "nodes": set(), "graph_t": 0.0, "menu": None, "menu_t": None, "shown_menu": None}

    def on_imu(msg: Imu) -> None:
        heartbeat()
        st["heading"] = (-yaw_deg(msg.orientation) + args.offset) % 360.0   # yaw is CCW; heading CW
        st["t"] = time.monotonic()

    def on_guard(msg: UInt8) -> None:
        st["guard"], st["guard_t"] = msg.data, time.monotonic()

    def on_joy(msg: Joy) -> None:
        if len(msg.buttons) > JOY_L1 and msg.buttons[JOY_L1]:
            st["l1_t"] = time.monotonic()

    def on_menu(msg: String) -> None:
        try:
            st["menu"], st["menu_t"] = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def on_mode(msg: String) -> None:
        st["tool"], st["tool_t"] = msg.data.strip().upper()[:12] or None, time.monotonic()

    def fresh(key: str, limit: float, now: float) -> bool:
        return st[key] is not None and now - st[key] <= limit

    def mode_now(now: float) -> tuple[str, str | None]:
        if now - st["graph_t"] >= GRAPH_EVERY_S:
            st["nodes"] = set(node.get_node_names())
            st["graph_t"] = now
        board = fresh("guard_t", BOARD_STALE_S, now)
        batt = {2: "BATT LOW", 3: "BATT CRIT"}.get(st["guard"]) if board else None
        if not board:
            return "NO BOARD", None
        if fresh("l1_t", MANUAL_HOLD_S, now):
            return "MANUAL", batt
        if st["tool"] and fresh("tool_t", MODE_STALE_S, now):
            return st["tool"], batt
        if "slam_toolbox" in st["nodes"]:
            return "MAPPING", batt
        if "bt_navigator" in st["nodes"]:
            return "NAV", batt
        return "IDLE", batt

    def tick() -> None:
        now = time.monotonic()
        live = st["t"] is not None and now - st["t"] <= STALE_S
        h = st["heading"]
        mode = mode_now(now)
        menu = st["menu"] if fresh("menu_t", MENU_STALE_S, now) else None
        key = json.dumps(menu, sort_keys=True) if menu else None
        if menu and menu.get("open"):
            if key != st["shown_menu"]:
                lcd.show(face.render_menu(menu["items"], menu["sel"], menu.get("running")))
                st["shown_menu"], st["shown_at"] = key, now
            return
        note = menu.get("note", "") if menu else ""
        if key != st["shown_menu"]:
            st["shown_menu"], st["shown_at"] = key, 0.0          # menu closed or note changed: redraw
        moved = (h is not None and (st["shown"] is None
                 or abs((h - st["shown"] + 180) % 360 - 180) >= REDRAW_DEG))
        if moved or live != st["shown_live"] or mode != st["shown_mode"] or now - st["shown_at"] >= REFRESH_S:
            lcd.show(face.note(face.render(h, live, *mode), note))
            st["shown"], st["shown_live"], st["shown_at"], st["shown_mode"] = h, live, now, mode

    node.create_subscription(Imu, args.topic, on_imu, qos_profile_sensor_data)
    node.create_subscription(UInt8, "/battery_guard", on_guard, qos_profile_sensor_data)
    node.create_subscription(Joy, "/joy", on_joy, qos_profile_sensor_data)
    node.create_subscription(String, "/rover_mode", on_mode, 10)
    node.create_subscription(String, "/rover_menu", on_menu, 10)
    node.create_timer(1.0 / args.hz, tick)
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    print(f"compass on the display from {args.topic}, offset {args.offset:+.1f} deg", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        lcd.off()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/imu_cal")
    ap.add_argument("--offset", type=float, default=float(os.environ.get("COMPASS_OFFSET_DEG", 0.0)),
                    help="degrees added to the heading (default $COMPASS_OFFSET_DEG or 0)")
    ap.add_argument("--hz", type=float, default=10.0, help="display updates per second at most")
    ap.add_argument("--png", help="render one frame to this file and exit")
    ap.add_argument("--heading", type=float, default=37.0, help="heading for --png")
    ap.add_argument("--mode", default="MAPPING", help="mode label for --png")
    ap.add_argument("--batt", help="battery warning for --png, e.g. 'BATT LOW'")
    ap.add_argument("--menu", type=int, help="render the gamepad menu with this item selected (--png)")
    ap.add_argument("--note", default="", help="note under the mode for --png")
    args = ap.parse_args()
    if args.png:
        f = Face()
        if args.menu is not None:
            f.render_menu(["EXPLORE", "PATROL", "MANUAL", "GO HOME", "TEACH HOME", "STOP"], args.menu,
                          None).save(args.png)
        else:
            f.note(f.render(args.heading, True, args.mode, args.batt), args.note).save(args.png)
        return 0
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
