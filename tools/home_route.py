#!/usr/bin/env python3
"""Return to home along a taught route.

  python3 tools/home_route.py teach [--out FILE]   record a route while you drive (hold L1)
  python3 tools/home_route.py go    [--route FILE] drive home along it

Teach: drive the rover with the gamepad from the open part of the house to the home spot (where
the dock will go). Every 0.25 m of travel the map pose is appended to the route; the last pose,
heading included, is home. Stop it (Ctrl-C or systemctl stop) once parked; the file is written
after every point, so stopping never loses the route.

Go: plan (frontier_explore's planner, careful mode allowed) to the nearest route point, then follow
the taught route point by point in straight legs, and finally turn to the home heading. The route
itself never changes. If the lidar guard stops the rover on it, something is standing there (a
person or a dog): it holds for up to WAIT_S, re-checking, then steps round by planning to a route
point past the obstacle and carries on from there.

Poses are in the map frame of the session that taught them: teach on the map that becomes
~/lidarbot/maps/home.* (slam session before saving it, or AMCL on it after). A new map needs a new
teach.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from frontier_explore import Frontier, REACHED  # noqa: E402
from move import wrap  # noqa: E402

import rclpy  # noqa: E402

ROUTE = Path.home() / "lidarbot/config/home_route.yaml"
STEP = 0.25        # m between taught points
WAIT_S = 60.0      # s to wait for someone to move off the route before stepping round
SKIP_AHEAD = 3     # route points past an obstacle to rejoin at


def teach(node: Frontier, out: Path) -> None:
    node.beacon.set("TEACH HOME")
    out.parent.mkdir(parents=True, exist_ok=True)
    route: list[list[float]] = []
    print(f"recording to {out}: drive with L1 held; stop me when parked at home", flush=True)
    try:
        while rclpy.ok():
            node.spin_for(0.2)
            p = node.map_pose(wait=1.0)
            if p is None:
                continue
            if not route or math.hypot(p[0] - route[-1][0], p[1] - route[-1][1]) >= STEP:
                route.append([round(p[0], 3), round(p[1], 3)])
                doc = {"recorded": time.strftime("%Y-%m-%d %H:%M"), "step_m": STEP,
                       "route": route, "home": [round(p[0], 3), round(p[1], 3), round(p[2], 4)]}
                out.write_text(yaml.safe_dump(doc, default_flow_style=None))
                print(f"  point {len(route)}: {p[0]:+.2f},{p[1]:+.2f}", flush=True)
            else:                               # parked: keep home's heading current
                doc = yaml.safe_load(out.read_text())
                doc["home"] = [route[-1][0], route[-1][1], round(p[2], 4)]
                out.write_text(yaml.safe_dump(doc, default_flow_style=None))
    except KeyboardInterrupt:
        pass
    print(f"route of {len(route)} points saved to {out}", flush=True)


def leg(node: Frontier, target: tuple[float, float]) -> str:
    """One straight leg to target: 'ok', 'blocked' or 'lost'."""
    pose = node.map_pose()
    if pose is None:
        return "lost"
    x, y, yaw = pose
    d = math.hypot(target[0] - x, target[1] - y)
    if d < 0.08:
        return "ok"
    turn = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
    if abs(turn) > math.radians(5):
        node.rotate(math.degrees(turn))
        node.stop()
        node.spin_for(0.3)
    if node.clearance(0.0) < node.stop_dist + 0.05:
        return "blocked"
    res = node.forward(d)
    node.stop()
    return "blocked" if res.startswith("STOPPED") or res == "timed out" else "ok"


def go(node: Frontier, path: Path) -> bool:
    doc = yaml.safe_load(path.read_text())
    route = [tuple(p) for p in doc["route"]]
    hx, hy, hyaw = doc["home"]
    node.beacon.set("GOING HOME")
    pose = node.map_pose()
    if pose is None:
        print("no map pose: is slam or AMCL running?", flush=True)
        return False
    i = min(range(len(route)), key=lambda k: math.hypot(route[k][0] - pose[0], route[k][1] - pose[1]))
    if math.hypot(route[i][0] - pose[0], route[i][1] - pose[1]) > REACHED:
        print(f"planning to the route (point {i + 1}/{len(route)})", flush=True)
        if not node.go_to(route[i], tries=12):
            print("couldn't reach the route", flush=True)
            return False
    j = i + 1
    while j < len(route):
        r = leg(node, route[j])
        if r == "ok":
            j += 1
            continue
        if r == "lost":
            node.spin_for(2.0)
            continue
        print(f"  something on the route before point {j + 1}: waiting up to {WAIT_S:.0f} s", flush=True)
        node.beacon.set("WAITING")
        end = time.monotonic() + WAIT_S
        while time.monotonic() < end and node.clearance(0.0) < node.stop_dist + 0.10:
            node.spin_for(1.0)
        node.beacon.set("GOING HOME")
        if node.clearance(0.0) >= node.stop_dist + 0.10:
            print("  clear again", flush=True)
            continue
        k = min(j + SKIP_AHEAD, len(route) - 1)
        print(f"  still there: stepping round to point {k + 1}", flush=True)
        node.back_off()
        if not node.go_to(route[k], tries=12):
            print("couldn't get round it", flush=True)
            return False
        j = k + 1
    if not node.go_to((hx, hy), tries=4):
        print("couldn't settle on the home spot", flush=True)
    pose = node.map_pose()
    if pose is not None:
        node.rotate(math.degrees(wrap(hyaw - pose[2])))
        node.stop()
        pose = node.map_pose()
    if pose is not None:
        print(f"home: {math.hypot(pose[0] - hx, pose[1] - hy) * 100:.0f} cm from the spot, "
              f"{math.degrees(wrap(pose[2] - hyaw)):+.0f} deg", flush=True)
    node.beacon.set("HOME")
    node.spin_for(3.0)
    return True


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["teach", "go"])
    ap.add_argument("--route", "--out", type=Path, default=ROUTE)
    args = ap.parse_args()
    rclpy.init()
    node = Frontier()
    try:
        node.wait_ready()
        if args.cmd == "teach":
            teach(node, args.route)
        else:
            sys.exit(0 if go(node, args.route) else 1)
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
