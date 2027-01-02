#!/usr/bin/env python3
"""Sweep a clear rectangle ahead in lanes, towing the Swiffer (hardware/cad/swiffer_hitch.py).

    python3 tools/sweep.py --plan      # measure the free rectangle and print the lanes; doesn't move
    python3 tools/sweep.py             # sweep it

Forward only: a towed head can't be backed up, and turning in place swings the pole into the
hitch's yaw stops. Lanes run straight ahead from the start pose, LANE apart, stepping to the side
with more room. Ends are joined by half-circle U-turns of radius >= R_MIN so the pole stays well
short of the stops (a towed head on a ~0.4 m pole nears 90 deg below ~0.4 m radius; the stops catch it). Lanes
are visited out of order to keep every U-turn that wide ("skip-row", as with a tractor and
trailer): 0, k, 1, k+1, 2, ... with U-turns of k and k-1 lanes, so 2k lanes (k >= 3: at least 1.0 m wide).

The free rectangle comes from one /scan with the robot still (beams under MIN_RANGE are the rover's
own parts). While driving, Mover.clearance() watches a robot-width corridor ahead: closer than
STOP_DIST and the robot holds; if it stays blocked for HOLD_S the sweep ends. The gamepad (L1)
overrides at any time in the firmware. Pose is the EKF's /odom. A log goes to
~/lidarbot/data/sweep_<UTC>.csv.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from move import Mover, init_ros, wrap  # noqa: E402

LANE = 0.20            # m between lanes (a Swiffer Sweeper head is ~0.25 m wide)
R_MIN = 0.30           # m, U-turn radius wanted; a narrower area gets down to 0.2 (pole nearer the stops)
SPEED = 0.12           # m/s
W_MAX = 1.0            # rad/s
LOOKAHEAD = 0.15       # m, pure pursuit
STOP_DIST = 0.30       # m from the robot's centre
HOLD_S = 8.0           # s blocked before giving up
MIN_RANGE = 0.20       # m: nearer returns are the rover itself
MARGIN = 0.22          # m of clear space kept round the swept area (robot half-width + slack)
MAX_LEN, MAX_WIDTH = 3.0, 2.0
STEP = 0.02            # m between path points
LOG_DIR = Path.home() / "lidarbot/data"


def scan_points(m: Mover) -> list[tuple[float, float]]:
    s = m.fresh_scans(3)[-1]
    pts = []
    for i, r in enumerate(s.ranges):
        if MIN_RANGE < r < s.range_max:
            a = s.angle_min + i * s.angle_increment
            pts.append((r * math.cos(a) - 0.028, r * math.sin(a)))
    return pts


def free_rects(pts: list[tuple[float, float]], side: int) -> list[tuple[float, float]]:
    """(length, width) pairs with x in [-MARGIN, length + MARGIN] and side*y in [-MARGIN, width + MARGIN]
    empty of scan points, for widths in 0.1 m steps; length and width are of the robot's path."""
    out = []
    for w10 in range(int(MAX_WIDTH * 10), 3, -1):
        w = w10 / 10
        near = min((x for x, y in pts if -MARGIN <= side * y <= w + MARGIN and x >= -MARGIN), default=math.inf)
        out.append((min(MAX_LEN, near - MARGIN), w))
    return out


def best_rect(pts, sides) -> tuple[float, float, int]:
    """Largest rectangle that fits the pattern (>= 1.0 m wide, >= 1.2 m long); else the largest."""
    cands = [(l, w, s) for s in sides for l, w in free_rects(pts, s)]
    ok = [c for c in cands if c[1] >= 1.0 - 1e-6 and c[0] >= 1.2]
    return max(ok or cands, key=lambda c: c[0] * c[1])


def lane_order(n: int, k: int) -> list[int]:
    order, lo, hi = [], 0, k
    while lo < k or hi < n:
        if lo < k and lo < n:
            order.append(lo)
        lo += 1
        if hi < n:
            order.append(hi)
        hi += 1
    return [i for i in order if i < n]


def plan(length: float, width: float, side: int) -> tuple[list[tuple[float, float]], list[int], float]:
    """Path in the start frame (x ahead, y left) as points every STEP m."""
    k_want = math.ceil(2 * R_MIN / LANE) + 1          # both U-turns (k and k-1 lanes) >= 2 R_MIN
    k = min(k_want, (int(width / LANE + 1e-6) + 1) // 2)
    if k < 3:
        raise SystemExit(f"too narrow: {width:.2f} m gives {2 * k} lanes, need 6+ (1.0 m)")
    n = 2 * k                                         # 0, k, 1, k+1, ... k-1, 2k-1
    order = lane_order(n, k)
    r_max = max(abs(b - a) for a, b in zip(order, order[1:])) * LANE / 2 if len(order) > 1 else 0
    x0, x1 = r_max, length - r_max   # U-turns stay inside [0, length]
    if x1 - x0 < 0.3:
        raise SystemExit(f"area too short for {r_max:.2f} m U-turns ({length:.2f} m)")
    pts: list[tuple[float, float]] = []

    def line(xa, xb, y):
        steps = max(1, int(abs(xb - xa) / STEP))
        pts.extend((xa + (xb - xa) * t / steps, y) for t in range(steps + 1))

    def uturn(x, ya, yb, out):      # half circle from (x, ya) to (x, yb), bulging out (+1 ahead / -1)
        r, yc = abs(yb - ya) / 2, (ya + yb) / 2
        steps = max(4, int(math.pi * r / STEP))
        s = 1 if yb > ya else -1
        for t in range(1, steps):
            th = math.pi * t / steps            # angle from the start point round the centre
            pts.append((x + out * r * math.sin(th), yc - s * r * math.cos(th)))

    for j, lane in enumerate(order):
        y = side * lane * LANE
        forward = j % 2 == 0
        xa, xb = ((0.0 if j == 0 else x0), x1) if forward else (x1, x0)
        line(xa, xb, y)
        if j + 1 < len(order):
            uturn(xb, y, side * order[j + 1] * LANE, 1 if forward else -1)
    return pts, order, r_max


def to_odom(pts, origin):
    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    return [(ox + x * c - y * s, oy + x * s + y * c) for x, y in pts]


def run(m: Mover, path: list[tuple[float, float]], log: csv.writer) -> str:
    i, t0, period = 0, time.monotonic(), 1 / 20
    limit = 3 * len(path) * STEP / SPEED + 2 * HOLD_S
    blocked_since = None
    nxt = time.monotonic()
    while True:
        rclpy.spin_once(m, timeout_sec=0.0)
        x, y, yaw = m.pose()
        # advance the nearest-point index (never backwards), then look ahead
        while i + 1 < len(path) and math.dist((x, y), path[i + 1]) <= math.dist((x, y), path[i]):
            i += 1
        if i >= len(path) - 2 and math.dist((x, y), path[-1]) < 0.05:
            return "done"
        if time.monotonic() - t0 > limit:
            return f"too slow: {limit:.0f} s and only at path point {i}/{len(path)}"
        j = i
        while j + 1 < len(path) and math.dist((x, y), path[j]) < LOOKAHEAD:
            j += 1
        tx, ty = path[j]
        alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
        ld = max(math.dist((x, y), (tx, ty)), 0.05)
        v = SPEED if abs(alpha) < math.radians(60) else 0.04
        w = max(-W_MAX, min(W_MAX, 2 * SPEED * math.sin(alpha) / ld))
        clear = m.clearance(0.0)
        if clear < STOP_DIST:
            v = w = 0.0
            blocked_since = blocked_since or time.monotonic()
            if time.monotonic() - blocked_since > HOLD_S:
                return f"blocked {clear:.2f} m ahead for {HOLD_S:.0f} s at path point {i}/{len(path)}"
        else:
            blocked_since = None
        m.send(v, w)
        log.writerow([f"{time.monotonic() - t0:.2f}", f"{x:.3f}", f"{y:.3f}", f"{yaw:.3f}", i,
                      f"{v:.3f}", f"{w:.3f}", f"{min(clear, 9.99):.2f}"])
        nxt += period
        time.sleep(max(0.0, nxt - time.monotonic()))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", action="store_true", help="measure and print the plan only")
    ap.add_argument("--margin", type=float, default=None, help="m kept clear round the path")
    ap.add_argument("--side", choices=["left", "right", "auto"], default="auto")
    args = ap.parse_args()
    if args.margin is not None:
        globals()["MARGIN"] = args.margin
    init_ros()
    m = Mover()
    try:
        m.wait_ready()
        pts = scan_points(m)
        sides = {"left": [1], "right": [-1], "auto": [1, -1]}[args.side]
        length, width, side = best_rect(pts, sides)
        print(f"free: {length:.2f} m ahead x {width:.2f} m to the {'left' if side > 0 else 'right'}")
        if width < 1.0 or length < 1.2:          # say which way the room is
            opts = []
            for deg in range(0, 360, 15):
                a = math.radians(deg)
                rot = [(x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)) for x, y in pts]
                l, w, sd = best_rect(rot, (1, -1))
                opts.append((l * w * (w >= 1.0 and l >= 1.2), deg if deg <= 180 else deg - 360, l, w, sd))
            ar, deg, l, w, sd = max(opts)
            print(f"best nearby: turn {deg:+d} deg (+ = left): {l:.2f} m ahead x {w:.2f} m to the "
                  f"{'left' if sd > 0 else 'right'}")
        path, order, r = plan(length, width, side)
        print(f"lanes {order} ({LANE} m apart), U-turn radius up to {r:.2f} m, "
              f"path {len(path) * STEP:.1f} m, ~{len(path) * STEP / SPEED / 60:.1f} min")
        if args.plan:
            return
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        name = LOG_DIR / time.strftime("sweep_%Y%m%dT%H%M%SZ.csv", time.gmtime())
        with open(name, "w", newline="") as f:
            log = csv.writer(f)
            log.writerow(["t", "x", "y", "yaw", "i", "v", "w", "clear"])
            result = run(m, to_odom(path, m.pose()), log)
        print(f"{result}; log {name}")
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        m.stop()
        m.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
