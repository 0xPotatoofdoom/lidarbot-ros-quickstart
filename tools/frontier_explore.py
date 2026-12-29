#!/usr/bin/env python3
"""Frontier exploration for mapping: drive to the edges between mapped floor and unknown.

slam_toolbox must be running. On the Pi (native):
    cd ~/lidarbot/tools && python3 frontier_explore.py [--minutes 25] [--no-return]

Each round:
  1. From /map: free cells next to unknown ones are frontier; group them, drop groups shorter
     than MIN_FRONTIER.
  2. Plan on the grid (breadth-first) through cells at least CLEAR m from anything occupied, to a
     cell near each frontier group that keeps GOAL_CLEAR from obstacles. Pick the best by path
     length minus a bonus for bigger groups.
  3. Shorten the path to straight segments (line of sight on the grid) and drive only the first,
     at most SEGMENT m, with move.py's slow, lidar-guarded rotate and forward. Then plan again on
     the updated map.
A goal the robot fails to reach twice is skipped. When nothing reachable is left (or time runs
out) it drives back to where it started, which gives slam_toolbox a loop to close.
explore.py scored headings by unknown cells along a straight line, which stops early in a room the
lidar has already swept; this one plans around furniture.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import urllib.request
from collections import deque

import cv2
import numpy as np

sys.path.insert(0, "/work/tools")
from explore import Explorer  # noqa: E402
from move import CORRIDOR_HALF, LINEAR_SPEED, STOP_DIST, wrap  # noqa: E402
from rover_mode import ModeBeacon  # noqa: E402
from ptz import aim  # noqa: E402

import rclpy  # noqa: E402

CLEAR = 0.22          # m from occupied cells for a cell to be drivable (robot half width 0.12 + margin)
BACK_OFF = 0.15       # m reversed after a blocked or stalled move, so it doesn't stay wedged (dog ramp)
BLOCK_EXPIRE = 60.0   # s a guard stop stays in the plans: dogs walk off, the walker gets moved
KEEP_OUT = 0.30       # m radius kept out of plans ahead of a stall: things the lidar passes over
WAYPOINT_GAP = 0.9    # m between revisit-pass waypoints
CAM_URL = "http://192.168.1.227/capture"
PHOTO_TILT = -40.0    # level (servo angle; the mount tilts -90..15, so up to 55 deg above level)
QUICK_SHOTS = [(-60.0, PHOTO_TILT), (0.0, PHOTO_TILT), (60.0, PHOTO_TILT)]
# Full grid at waypoints, for 3D reconstruction: level and 25 deg up all round, 50 deg up for
# ceilings and the tops of furniture. Neighbouring shots overlap by about a third (the GC2145 sees
# roughly 65 x 50 deg), which COLMAP needs to chain them.
FULL_SHOTS = ([(p, -40.0) for p in (-90.0, -45.0, 0.0, 45.0, 90.0)]
              + [(p, -15.0) for p in (90.0, 45.0, 0.0, -45.0, -90.0)]
              + [(p, 10.0) for p in (-60.0, 0.0, 60.0)])
SEG_MARGIN = 0.10     # m beyond CLEAR that straight segments keep from walls (map error; the guard's
                      # corridor is 0.19 m each side, so segments that shaved corners kept tripping it)
TIGHT_CLEAR = 0.16    # m: careful-mode plans (robot half width 0.12 + 4 cm) when nothing fits CLEAR
# Careful mode, for gaps between stools and chairs: the guard narrowed to the body plus 2 cm, a
# shorter stop distance (the front is 0.11 m from the centre) and half speed. Swiffer off only:
# the head is wider than the body (--no-careful when it's on).
CAREFUL_CORRIDOR = 0.14
CAREFUL_STOP = 0.22
CAREFUL_SPEED = 0.07
CAREFUL_SEGMENT = 0.5
MIN_STEP = 0.15       # m: shortest leg worth driving; shorter line-of-sight legs step along the path
CAREFUL_SPECK = 3     # cells: occupied blobs up to this size are left to the live guard in careful plans
GOAL_CLEAR = 0.40     # m: goals keep this much room so forward() won't stop short (it stops at 0.35)
MIN_FRONTIER = 8      # cells (0.4 m) for a frontier group to count
SIZE_BONUS = 0.03     # m of path traded for each frontier cell
SEGMENT = 1.0         # m driven before planning again
REACHED = 0.30        # m from a goal counts as there
START_FREE = 0.30     # m around the robot treated as drivable (it may start near a wall)


class Grid:
    def __init__(self, msg, despeckle: int = 0) -> None:
        """despeckle: treat occupied blobs of at most this many cells as free (chair and stool legs
        scatter dots that slam redraws each pass; the live lidar guard handles them instead)."""
        i = msg.info
        self.res, self.ox, self.oy = i.resolution, i.origin.position.x, i.origin.position.y
        g = np.asarray(msg.data, dtype=np.int16).reshape(i.height, i.width)
        self.free = (g >= 0) & (g < 20)
        self.occ = g >= 65
        if despeckle:
            n, labels, stats, _ = cv2.connectedComponentsWithStats(self.occ.astype(np.uint8), connectivity=8)
            small = np.isin(labels, [k for k in range(1, n) if stats[k, cv2.CC_STAT_AREA] <= despeckle])
            self.occ &= ~small
            self.free |= small
        self.unknown = g < 0
        dist = cv2.distanceTransform((~self.occ).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        self.dist = dist
        self.drive = self.free & (dist >= CLEAR)

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)     # row, col

    def xy(self, r: int, c: int) -> tuple[float, float]:
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.free.shape[0] and 0 <= c < self.free.shape[1]


def bfs(grid: Grid, start: tuple[int, int], passable: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    h, w = passable.shape
    dist = np.full((h, w), np.inf)
    parent = np.full((h, w), -1, dtype=np.int64)
    dist[start] = 0.0
    q = deque([start])
    steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    # Cells closer to walls than CLEAR + SEG_MARGIN cost 3x, so paths go through the middle of
    # doorways instead of shaving the jamb (which trips the lidar guard).
    cost = np.where(grid.dist >= CLEAR + SEG_MARGIN, 1.0, 3.0)
    while q:                                   # label-correcting search with diagonal steps; fine at 5 cm
        r, c = q.popleft()
        d = dist[r, c]
        for dr, dc, k in steps:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < h and 0 <= nc < w and passable[nr, nc]):
                continue
            nd = d + k * cost[nr, nc]
            if dist[nr, nc] > nd:
                dist[nr, nc] = nd
                parent[nr, nc] = r * w + c
                q.append((nr, nc))
    return dist * grid.res, parent


def path_to(parent: np.ndarray, goal: tuple[int, int]) -> list[tuple[int, int]]:
    w = parent.shape[1]
    out = [goal]
    p = parent[goal]
    while p >= 0:
        out.append((int(p // w), int(p % w)))
        p = parent[out[-1]]
    return out[::-1]


def line_clear(passable: np.ndarray, a: tuple[int, int], b: tuple[int, int]) -> bool:
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    for t in np.linspace(0.0, 1.0, n + 1):
        r, c = round(a[0] + (b[0] - a[0]) * t), round(a[1] + (b[1] - a[1]) * t)
        if not passable[r, c]:
            return False
    return True


def first_segment(passable: np.ndarray, path: list[tuple[int, int]]) -> tuple[int, int]:
    """Farthest path cell reachable from the start in a straight line."""
    best = path[min(1, len(path) - 1)]
    for cell in path[1:]:
        if line_clear(passable, path[0], cell):
            best = cell
    return best


class Frontier(Explorer):
    def __init__(self) -> None:
        super().__init__()
        self.failed: dict[tuple[float, float], int] = {}
        self.allow_careful = True
        self.careful = False
        self.keepout: list[tuple[float, float, float]] = []    # x, y, expiry (monotonic s; inf = for good)
        self.photo_dir: str | None = None
        self.photos = 0
        self.beacon = ModeBeacon(self, "EXPLORING")

    def back_off(self) -> None:
        """Reverse a little after a failed move. Marks a keep-out spot ahead if the move stalled."""
        print("    backing off:", self.forward(-BACK_OFF), flush=True)
        self.stop()
        self.spin_for(0.5)

    def note_block(self) -> None:
        """Remember what the lidar guard stopped at, so the next plan goes round it. Thin things
        (walker and chair legs) stop the guard but often don't make it into slam's map, and the
        planner kept sending the rover straight back at them."""
        pose = self.map_pose()
        if pose is None:
            return
        c = self.clearance(0.0)
        if not math.isfinite(c) or c > 1.0:
            return
        x, y, yaw = pose
        spot = (x + (c + 0.05) * math.cos(yaw), y + (c + 0.05) * math.sin(yaw))
        grid = Grid(self.map)
        r, k = grid.cell(*spot)
        if grid.inside(r, k) and grid.dist[r, k] < 0.12:
            print("    stopped by a wall in the map (cut too close)", flush=True)
            return
        self.keepout.append((*spot, time.monotonic() + BLOCK_EXPIRE))
        print(f"    obstacle not in the map at {spot[0]:+.2f},{spot[1]:+.2f}: planning round it", flush=True)

    def note_stall(self, pose) -> None:
        x, y, yaw = pose
        spot = (x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw))
        self.keepout.append((*spot, math.inf))
        print(f"    keep-out added at {spot[0]:+.2f},{spot[1]:+.2f} (stalled: lidar can't see it)", flush=True)

    def take_photos(self, label: str, shots=None) -> None:
        """Stills at the given (pan, tilt) servo angles with the map pose, for 3D reconstruction."""
        if not self.photo_dir:
            return
        self.stop()
        for pan, tilt in shots or QUICK_SHOTS:
            got = aim(self, pan, tilt)
            self.spin_for(0.3)
            pose = self.map_pose()
            try:
                jpg = urllib.request.urlopen(CAM_URL, timeout=4).read()
            except OSError as e:
                print(f"    photo failed: {e}", flush=True)
                continue
            self.photos += 1
            name = f"{self.photos:05d}.jpg"
            with open(os.path.join(self.photo_dir, name), "wb") as f:
                f.write(jpg)
            with open(os.path.join(self.photo_dir, "poses.jsonl"), "a") as f:
                f.write(json.dumps({"file": name, "t": time.time(), "label": label, "map_pose": pose,
                                    "pan": got.x if got else pan, "tilt": got.y if got else tilt,
                                    "pan_confirmed": got is not None}) + "\n")
        aim(self, 0.0, PHOTO_TILT)

    def wait_map(self, timeout: float = 10.0) -> bool:
        end = time.monotonic() + timeout
        while self.map is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.map is not None

    def fail(self, goal: tuple[float, float]) -> None:
        """Count a failure against the nearest earlier failed goal within 0.5 m (goals shift a little
        each round; counting them separately kept it retrying one blocked spot for 10 rounds)."""
        near = [k for k in self.failed if math.hypot(goal[0] - k[0], goal[1] - k[1]) < 0.5]
        key = near[0] if near else (round(goal[0], 2), round(goal[1], 2))
        self.failed[key] = self.failed.get(key, 0) + 1

    def blocked(self, x: float, y: float) -> bool:
        return any(n >= 2 and math.hypot(x - fx, y - fy) < 0.5 for (fx, fy), n in self.failed.items())

    def plan(self, pose, home=None):
        """Like plan_with(), falling back to tighter clearance when nothing fits (out of a pocket)."""
        p = self.plan_with(pose, home, CLEAR)
        self.careful = False
        if p is None and self.allow_careful:
            p = self.plan_with(pose, home, TIGHT_CLEAR)
            if p is not None:
                self.careful = True
                print(f"    careful mode: plan with {TIGHT_CLEAR:.2f} m clearance, half speed", flush=True)
        return p

    def set_guard(self, careful: bool) -> None:
        self.corridor_half = CAREFUL_CORRIDOR if careful else CORRIDOR_HALF
        self.stop_dist = CAREFUL_STOP if careful else STOP_DIST
        self.linear_speed = CAREFUL_SPEED if careful else LINEAR_SPEED

    def plan_with(self, pose, home, clear: float):
        """(goal xy, path cells, grid, passable) for the best frontier, or for home if given."""
        grid = Grid(self.map, despeckle=CAREFUL_SPECK if clear < CLEAR else 0)
        x, y, _ = pose
        start = grid.cell(x, y)
        if not grid.inside(*start):
            return None
        rr, cc = np.ogrid[:grid.free.shape[0], :grid.free.shape[1]]
        near = (rr - start[0]) ** 2 + (cc - start[1]) ** 2 <= (START_FREE / grid.res) ** 2
        passable = (grid.free & (grid.dist >= clear)) | (near & ~grid.occ)
        now = time.monotonic()
        self.keepout = [k for k in self.keepout if k[2] > now]
        for kx, ky, _ in self.keepout:
            kr, kc = grid.cell(kx, ky)
            passable &= (rr - kr) ** 2 + (cc - kc) ** 2 > (KEEP_OUT / grid.res) ** 2
        dist, parent = bfs(grid, start, passable)
        if home is not None:
            goal = grid.cell(*home)
            if not grid.inside(*goal):
                return None
            if np.isfinite(dist[goal]):
                g = goal
            else:                               # nearest reachable cell to the goal, within 0.4 m
                off = np.hypot(rr - goal[0], cc - goal[1]) * grid.res
                reach = np.isfinite(dist) & (off < 0.4)
                if not reach.any():
                    return None
                g = np.unravel_index(np.argmin(np.where(reach, off, np.inf)), dist.shape)
            return grid.xy(*g), path_to(parent, g), grid, passable
        unk = grid.unknown.astype(np.uint8)
        touches = cv2.dilate(unk, np.ones((3, 3), np.uint8)) > 0
        front = (grid.free & touches).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(front, connectivity=8)
        goal_ok = np.isfinite(dist) & (grid.dist >= GOAL_CLEAR)
        for (fx, fy), n_fail in self.failed.items():   # whole area round a twice-failed goal, not just the spot
            if n_fail >= 2:
                fr, fc = grid.cell(fx, fy)
                goal_ok &= (rr - fr) ** 2 + (cc - fc) ** 2 > (0.5 / grid.res) ** 2
        best = None
        for k in range(1, n):
            size = stats[k, cv2.CC_STAT_AREA]
            if size < MIN_FRONTIER:
                continue
            group = (labels == k).astype(np.uint8)
            around = cv2.dilate(group, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))) > 0   # 0.5 m
            cand = goal_ok & around
            if not cand.any():
                continue
            g = np.unravel_index(np.argmin(np.where(cand, dist, np.inf)), dist.shape)
            gx, gy = grid.xy(*g)
            if self.blocked(gx, gy) or math.hypot(gx - x, gy - y) < REACHED:
                continue
            score = dist[g] - SIZE_BONUS * size
            if best is None or score < best[0]:
                best = (score, (gx, gy), g, size)
        if best is None:
            return None
        _, gxy, g, size = best
        print(f"  frontier of {size} cells, goal {gxy[0]:+.2f},{gxy[1]:+.2f}, path {dist[g]:.2f} m", flush=True)
        return gxy, path_to(parent, g), grid, passable

    def drive_toward(self, pose, plan) -> bool:
        """Drive the first straight segment of the plan. False if the lidar stopped it early."""
        self.set_guard(self.careful)
        try:
            return self._drive_toward(pose, plan)
        finally:
            self.set_guard(False)

    def _drive_toward(self, pose, plan) -> bool:
        gxy, path, grid, passable = plan
        x, y, yaw = pose
        rr, cc = np.ogrid[:passable.shape[0], :passable.shape[1]]
        here = (rr - path[0][0]) ** 2 + (cc - path[0][1]) ** 2 <= (START_FREE / grid.res) ** 2
        roomy = passable & ((grid.dist >= CLEAR + SEG_MARGIN) | here)
        seg = first_segment(roomy, path)
        if seg == path[min(1, len(path) - 1)]:  # nothing roomy in line of sight: fall back
            seg = first_segment(passable, path)
        if math.dist(grid.xy(*seg), (x, y)) < MIN_STEP and len(path) > 1:
            # Line of sight blocked right next to the robot (a keep-out or a speck clipping the
            # line): step along the path itself instead of declaring the leg done without moving
            # (that burned all 8 tries in 2 s and skipped waypoints on 2026-12-23).
            k = next((i for i, c in enumerate(path) if math.dist(grid.xy(*c), (x, y)) >= MIN_STEP),
                     len(path) - 1)
            seg = path[k]
        tgt = grid.xy(*seg)
        dx, dy = tgt[0] - x, tgt[1] - y
        d = min(CAREFUL_SEGMENT if self.careful else SEGMENT, math.hypot(dx, dy))
        turn = wrap(math.atan2(dy, dx) - yaw)
        if abs(turn) > math.radians(5):
            print("   ", self.rotate(math.degrees(turn)), flush=True)
            self.stop()
            self.spin_for(0.5)
        if d < 0.08:
            return math.dist(gxy, (x, y)) < REACHED     # only "done" if actually at the goal
        if self.clearance(0.0) < self.stop_dist + 0.05:
            print("    blocked ahead after turning", flush=True)
            self.note_block()
            self.back_off()
            return False
        res = self.forward(d)
        print("   ", res, flush=True)
        self.stop()
        if res == "timed out":                  # wheels turning, going nowhere: wedged on something low
            self.note_stall(pose_after if (pose_after := self.map_pose()) else pose)
            self.back_off()
        elif res.startswith("STOPPED"):
            self.note_block()
            self.back_off()
        self.spin_for(1.2)                      # let slam_toolbox take the new scans
        return not res.startswith("STOPPED") and res != "timed out"

    def waypoints(self, pose) -> list[tuple[float, float]]:
        """Spread-out reachable spots with room around them (farthest-point order from here)."""
        grid = Grid(self.map)
        start = grid.cell(pose[0], pose[1])
        rr, cc = np.ogrid[:grid.free.shape[0], :grid.free.shape[1]]
        near = (rr - start[0]) ** 2 + (cc - start[1]) ** 2 <= (START_FREE / grid.res) ** 2
        dist, _ = bfs(grid, start, (grid.free & (grid.dist >= TIGHT_CLEAR)) | (near & ~grid.occ))
        cand = np.isfinite(dist) & (grid.dist >= GOAL_CLEAR)
        pts = np.argwhere(cand)
        if len(pts) == 0:
            return []
        xy = np.array([grid.xy(r, c) for r, c in pts])
        chosen: list[tuple[float, float]] = []
        d = np.hypot(xy[:, 0] - pose[0], xy[:, 1] - pose[1])
        while True:
            i = int(np.argmax(d))
            if d[i] < WAYPOINT_GAP:
                break
            chosen.append((float(xy[i, 0]), float(xy[i, 1])))
            d = np.minimum(d, np.hypot(xy[:, 0] - xy[i, 0], xy[:, 1] - xy[i, 1]))
        # visit in nearest-neighbour order from here
        order, here = [], (pose[0], pose[1])
        while chosen:
            j = min(range(len(chosen)), key=lambda k: math.hypot(chosen[k][0] - here[0], chosen[k][1] - here[1]))
            here = chosen.pop(j)
            order.append(here)
        return order

    def go_to(self, goal: tuple[float, float], tries: int = 8) -> bool:
        """Drive segment by segment to goal; gives up after 2 failed segments."""
        fails = 0
        for _ in range(tries):
            pose = self.map_pose()
            if pose is None:
                self.spin_for(2.0)
                continue
            if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) < REACHED:
                return True
            p = self.plan(pose, home=goal)
            if p is None and any(math.isfinite(k[2]) for k in self.keepout):
                wait = min(k[2] for k in self.keepout if math.isfinite(k[2])) - time.monotonic()
                print(f"    no way round a recent stop: waiting {max(wait, 0):.0f} s for it to clear", flush=True)
                self.spin_for(max(wait, 0) + 0.5)
                p = self.plan(pose, home=goal)
            if p is None:
                return False
            if math.hypot(pose[0] - p[0][0], pose[1] - p[0][1]) < REACHED:
                return True                     # as close as the map allows
            if not self.drive_toward(pose, p):
                fails += 1
                if fails >= 2:
                    return False
        return False


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--minutes", type=float, default=25.0)
    ap.add_argument("--no-return", action="store_true", help="don't drive back to the start at the end")
    ap.add_argument("--passes", type=int, default=0,
                    help="after the frontiers run out, revisit the whole map this many times (sharper walls)")
    ap.add_argument("--photos", metavar="DIR", help="save camera stills with map poses here")
    ap.add_argument("--patrol", action="store_true",
                    help="skip exploring: revisit the map's waypoints over and over until --minutes runs out")
    ap.add_argument("--no-careful", action="store_true",
                    help="never squeeze through tight gaps (use with the Swiffer on: its head is wider)")
    ap.add_argument("--full-photos", action="store_true",
                    help="at revisit waypoints shoot the full pan/tilt grid (13 stills, about 20 s) for 3D")
    args = ap.parse_args()
    rclpy.init()
    node = Frontier()
    try:
        node.allow_careful = not args.no_careful
        node.wait_ready()
        if not node.wait_map():
            print("no /map: is slam_toolbox running?")
            return
        node.spin_for(1.0)
        home = node.map_pose()
        if home is None:
            print("no map -> base_footprint transform")
            return
        print(f"start at {home[0]:+.2f},{home[1]:+.2f}", flush=True)
        if args.photos:
            os.makedirs(args.photos, exist_ok=True)
            node.photo_dir = args.photos
            node.take_photos("start", FULL_SHOTS if args.full_photos else None)
        end = time.monotonic() + args.minutes * 60
        rounds = 0
        if args.patrol:
            args.passes = 1000
            node.beacon.set("PATROL")
        while not args.patrol and time.monotonic() < end:
            rounds += 1
            node.spin_for(0.3)
            pose = node.map_pose()
            if pose is None:
                print("pose lost; waiting", flush=True)
                node.spin_for(2.0)
                continue
            print(f"round {rounds}: at {pose[0]:+.2f},{pose[1]:+.2f}", flush=True)
            p = node.plan(pose)
            if p is None:
                print("no reachable frontier left: map done", flush=True)
                break
            ok = node.drive_toward(pose, p)
            if not ok:
                node.fail(p[0])
            elif args.photos and rounds % 2 == 0:
                node.take_photos(f"round {rounds}")
        else:
            if not args.patrol:
                print("time limit reached", flush=True)
        for n in range(args.passes):
            if time.monotonic() >= end:
                break
            pose = node.map_pose()
            if pose is None:
                break
            wps = node.waypoints(pose)
            if n % 2:
                wps.reverse()                   # come at things from the other side
            print(f"pass {n + 1}{'' if args.patrol else '/' + str(args.passes)}: {len(wps)} waypoints", flush=True)
            node.beacon.set(f"PATROL {n + 1}" if args.patrol else f"PASS {n + 1}")
            for i, wp in enumerate(wps):
                if time.monotonic() >= end:
                    print("time limit reached", flush=True)
                    break
                ok = node.go_to(wp)
                print(f"  waypoint {i + 1}/{len(wps)} {wp[0]:+.2f},{wp[1]:+.2f}: "
                      f"{'reached' if ok else 'skipped'}", flush=True)
                if ok:
                    node.take_photos(f"pass {n + 1} wp {i + 1}", FULL_SHOTS if args.full_photos else None)
        if not args.no_return:
            print("returning to the start", flush=True)
            node.beacon.set("RETURNING")
            fails = 0
            for _ in range(15):
                pose = node.map_pose()
                if pose is None or math.hypot(pose[0] - home[0], pose[1] - home[1]) < REACHED:
                    break
                p = node.plan(pose, home=home[:2])
                if p is None:
                    print("  no path home", flush=True)
                    break
                if node.drive_toward(pose, p):
                    fails = 0
                else:
                    fails += 1
                    if fails >= 3:
                        print("  blocked 3 times on the way home: stopping here", flush=True)
                        break
            pose = node.map_pose()
            if pose:
                print(f"finished at {pose[0]:+.2f},{pose[1]:+.2f} "
                      f"({math.hypot(pose[0] - home[0], pose[1] - home[1]):.2f} m from the start)", flush=True)
            if node.photos:
                print(f"{node.photos} photos in {node.photo_dir}", flush=True)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
