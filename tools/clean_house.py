#!/usr/bin/env python3
"""Sweep every reachable floor of the saved map with the towed Swiffer (hardware/cad/swiffer_hitch.py).

    python3 tools/clean_house.py --plan     # relocalize, plan, write ~/lidarbot/data/clean_plan.png
    python3 tools/clean_house.py            # ... and drive it

Clearance: the robot's centre stays CLEAR from anything the map doesn't call free (unknown counts
as a wall). That is the Swiffer head's half-width (HEAD_W / 2, wider than the body's 0.105 m) plus a
few cm of slack, so the head runs ~4 cm off walls; lane ends stop END_EXTRA sooner, since the body
is longer than it is wide.

Coverage: two loops round every wall and piece of furniture (robot centre CLEAR and CLEAR + LANE
from them, so the head's outer edge runs ~4 cm off the wall), then straight lanes LANE apart over
the inside, at least CLEAR + 2 LANE from walls so a U-turn at a lane end fits inside the loops.
The inside is cut into boustrophedon cells along x; a cell that is a corridor (much longer than
wide) is re-laned along its length. A corridor too narrow for inside lanes (the hallway) is covered
by the two loops alone: down one side and back up the other, twice.

Route: greedy, forward only (a towed head can't be backed up). From the robot's pose it takes the
nearest unswept lane or loop, either way round (a loop from its nearest point), joined by the
shortest collision-free Dubins path of turn radius R_TURN (wide enough that the pole stays clear
of the hitch's yaw stops); within a cell this gives skip-row order by itself. When no Dubins path
fits, it transits on an A* path through the clearance map.

Driving: pure pursuit on the map pose (AMCL's latest map -> odom with the latest odom -> base, so
the pose is current even when AMCL's own transform is a few seconds old). Three things stop it:
- lidar: a body-wide corridor ahead in /scan closer than STOP_DIST: hold; still there after HOLD_S
  and it goes into the map, the lane is cut round it, and the route is replanned
- camera: the lidar's beam is ~15 cm up and passes over low things (a dog ramp, toys, cables).
  The camera is aimed at the floor ahead (pan 0, tilt -53) and tools/floor_obstacles.py finds
  where objects meet the floor, 0.3-1.5 m ahead in its ~35 deg view. Anything it sees within
  CAM_RANGE goes into the map at once; if that blocks the next stretch of path, replan
- stall: driving but odom says it hasn't moved STALL_M in STALL_S (wedged on something nothing
  saw): mark the spot ahead, back off BACKOFF_M (a short, slow reverse; the head barely swings),
  replan The gamepad
(L1) overrides at any time in the firmware. Log: ~/lidarbot/data/clean_<UTC>.csv.
"""
from __future__ import annotations

import argparse
import csv
import heapq
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

LANE = 0.20            # m between lanes
HEAD_W = 0.26          # m, Swiffer Sweeper head width
CLEAR = 0.17           # m, robot centre to walls (head half-width 0.13 + slack and map/AMCL error)
END_EXTRA = 0.05       # m, lane ends: the body's front is 0.11 m from its centre
R_TURN = 0.25          # m, Dubins turn radius
MIN_LANE = 0.30        # m, shorter runs aren't worth a turn
MIN_LOOP = 1.2         # m, shorter loops (round a chair leg) are skipped
STEP = 0.02            # m between path points
SPEED = 0.12           # m/s
SLOW = 0.05            # m/s when the target is well off the nose
W_MAX = 1.0            # rad/s
LOOKAHEAD = 0.15       # m
STOP_DIST = 0.15       # m from the robot's centre (front is 0.11)
CORRIDOR = 0.13        # m half-width watched ahead (body 0.105)
HOLD_S = 5.0           # s blocked before routing round it
MIN_RANGE = 0.20       # m: nearer returns are the rover itself
CAM_URL = "http://192.168.1.227:81/stream"
CAM_TILT = -53.0       # floor_obstacles.DRIVE_TILT
CAM_FX = 1000.0        # 640x480; docs/06-camera.md (the calibration file went with Yahboom's image)
CAM_RANGE = 1.0        # m: camera obstacles nearer than this go into the map
CAM_WARMUP = 6         # frames for the floor colour model before detections count
CHECK_AHEAD = 0.8      # m of path re-checked against the map after a new obstacle
STALL_S, STALL_M = 2.5, 0.03
BACKOFF_M = 0.10
LASER_X = -0.028
ROOT = Path.home() / "lidarbot"
MAP = ROOT / "maps/home.yaml"
LOG_DIR = ROOT / "data"


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- map
class Grid:
    def __init__(self, yaml_path: Path):
        import yaml
        from PIL import Image
        meta = yaml.safe_load(open(yaml_path))
        img = np.array(Image.open(yaml_path.parent / meta["image"]))[::-1]   # row 0 = lowest y
        self.res = float(meta["resolution"])
        self.ox, self.oy = meta["origin"][:2]
        self.free_map = img >= 250                                         # trinary: 254 free
        self.extra = np.zeros_like(self.free_map)                          # obstacles found live
        self.update()

    def update(self) -> None:
        blocked = (~self.free_map) | self.extra
        self.dt = _distance(~blocked) * self.res                           # m to nearest blocked cell
        self.F = self.dt >= CLEAR

    def cell(self, x: float, y: float) -> tuple[int, int]:
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)

    def world(self, r: float, c: float) -> tuple[float, float]:
        return self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res

    def ok(self, x: float, y: float, need: float = CLEAR) -> bool:
        r, c = self.cell(x, y)
        return 0 <= r < self.dt.shape[0] and 0 <= c < self.dt.shape[1] and self.dt[r, c] >= need

    def path_ok(self, pts, need: float = CLEAR) -> bool:
        return all(self.ok(x, y, need) for x, y, *_ in pts)

    def add_obstacle(self, pts_world, radius: float = 0.05) -> None:
        k = max(1, int(radius / self.res))
        for x, y in pts_world:
            r, c = self.cell(x, y)
            self.extra[max(0, r - k):r + k + 1, max(0, c - k):c + k + 1] = True
        self.update()


def _distance(mask: np.ndarray) -> np.ndarray:
    """Distance in cells from each True cell to the nearest False one."""
    try:
        import cv2
        return cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    except ImportError:
        from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(mask)


# ---------------------------------------------------------------- lanes
def runs(line: np.ndarray, min_cells: int) -> list[tuple[int, int]]:
    out, start = [], None
    for i, v in enumerate(list(line) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if i - start >= min_cells:
                out.append((start, i - 1))
            start = None
    return out


def make_lanes(g: Grid) -> list[dict]:
    """Lanes as dicts {pts: (N, 2) array, cell: id}."""
    step = max(1, round(LANE / g.res))
    min_cells = math.ceil((MIN_LANE + 2 * END_EXTRA) / g.res)
    F = g.dt >= CLEAR + 2 * LANE
    rows = list(range(step // 2, F.shape[0], step))
    # boustrophedon cells along x: a run continues the cell above it only one-to-one
    cells: list[list[tuple[int, int, int]]] = []
    prev: list[tuple[int, int, int]] = []           # (c0, c1, cell id)
    for r in rows:
        cur = []
        rr = runs(F[r], min_cells)
        for c0, c1 in rr:
            over = [p for p in prev if p[0] <= c1 and c0 <= p[1]]
            if len(over) == 1 and sum(1 for q0, q1 in rr if q0 <= over[0][1] and over[0][0] <= q1) == 1:
                cid = over[0][2]
            else:
                cid = len(cells)
                cells.append([])
            cells[cid].append((r, c0, c1))
            cur.append((c0, c1, cid))
        prev = cur
    lanes = []
    for cid, cell in enumerate(cells):
        cmin, cmax = min(c[1] for c in cell), max(c[2] for c in cell)
        width = (cmax - cmin) * g.res
        height = len(cell) * LANE
        if height > 1.5 * width and width < 1.6:     # a corridor: lanes along it instead
            region = np.zeros_like(F)
            for r, c0, c1 in cell:
                region[max(0, r - step // 2 - 1):r + step - step // 2 + 1, c0:c1 + 1] = True
            M = F & region
            cols = [c for c in range(cmin, cmax + 1) if M[:, c].any()]
            if cols:
                n = max(1, math.ceil((cols[-1] - cols[0]) * g.res / LANE - 1e-6))
                for k in range(n + 1):
                    c = round(cols[0] + k * (cols[-1] - cols[0]) / n) if n else cols[0]
                    for r0, r1 in runs(M[:, c], min_cells):
                        lanes.append(dict(cell=cid, pts=_line(g, (r0, c), (r1, c))))
                continue
        for r, c0, c1 in cell:
            lanes.append(dict(cell=cid, pts=_line(g, (r, c0), (r, c1))))
    return lanes + make_loops(g, len(cells))


def make_loops(g: Grid, first_id: int) -> list[dict]:
    """Closed paths CLEAR and CLEAR + LANE from every wall and obstacle (contours of the clearance)."""
    import cv2
    loops = []
    for k, d in enumerate((CLEAR, CLEAR + LANE)):
        mask = (g.dt >= d).astype(np.uint8)
        contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        for c in contours:
            c = cv2.approxPolyDP(c, 1.0, True)[:, 0, :]          # (col, row)
            if len(c) < 3:
                continue
            pts = [g.world(r, col) for col, r in c] + [g.world(c[0][1], c[0][0])]
            dense = []
            for p, q in zip(pts, pts[1:]):
                dense += _seg(p, q)
            if len(dense) * STEP < MIN_LOOP:
                continue
            arr = np.array(dense)
            n = 4                                                # smooth the cell staircase a little
            sm = np.array([arr[[(i + j) % len(arr) for j in range(-n, n + 1)]].mean(0) for i in range(len(arr))])
            loops.append(dict(cell=first_id + len(loops), pts=sm, closed=True))
    return loops


def _line(g: Grid, a, b) -> np.ndarray:
    (xa, ya), (xb, yb) = g.world(*a), g.world(*b)
    d = math.hypot(xb - xa, yb - ya)
    ux, uy = (xb - xa) / d, (yb - ya) / d
    xa, ya, xb, yb = xa + ux * END_EXTRA, ya + uy * END_EXTRA, xb - ux * END_EXTRA, yb - uy * END_EXTRA
    n = max(2, int((d - 2 * END_EXTRA) / STEP) + 1)
    t = np.linspace(0, 1, n)[:, None]
    return np.hstack([xa + (xb - xa) * t, ya + (yb - ya) * t])


def split_lane(g: Grid, pts: np.ndarray) -> list[np.ndarray]:
    ok = np.array([g.ok(x, y) for x, y in pts])
    out = []
    for a, b in runs(ok, math.ceil(MIN_LANE / STEP)):
        out.append(pts[a:b + 1])
    return out


# ---------------------------------------------------------------- Dubins
def _m2pi(a: float) -> float:
    return a % (2 * math.pi)


def dubins(q0, q1, r: float):
    """Shortest Dubins path from pose q0 to q1 (x, y, yaw): list of (length m, [poses]) candidates
    sorted by length; each is sampled every STEP."""
    dx, dy = q1[0] - q0[0], q1[1] - q0[1]
    D = math.hypot(dx, dy) / r
    th = math.atan2(dy, dx)
    a, b = _m2pi(q0[2] - th), _m2pi(q1[2] - th)
    sa, sb, ca, cb, cab = math.sin(a), math.sin(b), math.cos(a), math.cos(b), math.cos(a - b)
    words = []
    p2 = 2 + D * D - 2 * cab + 2 * D * (sa - sb)
    if p2 >= 0:
        tmp = math.atan2(cb - ca, D + sa - sb)
        words.append(("LSL", _m2pi(-a + tmp), math.sqrt(p2), _m2pi(b - tmp)))
    p2 = 2 + D * D - 2 * cab + 2 * D * (sb - sa)
    if p2 >= 0:
        tmp = math.atan2(ca - cb, D - sa + sb)
        words.append(("RSR", _m2pi(a - tmp), math.sqrt(p2), _m2pi(-b + tmp)))
    p2 = -2 + D * D + 2 * cab + 2 * D * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(-ca - cb, D + sa + sb) - math.atan2(-2.0, p)
        words.append(("LSR", _m2pi(-a + tmp), p, _m2pi(-b + tmp)))
    p2 = -2 + D * D + 2 * cab - 2 * D * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        tmp = math.atan2(ca + cb, D - sa - sb) - math.atan2(2.0, p)
        words.append(("RSL", _m2pi(a - tmp), p, _m2pi(b - tmp)))
    tmp = (6 - D * D + 2 * cab + 2 * D * (sa - sb)) / 8
    if abs(tmp) <= 1:
        p = _m2pi(2 * math.pi - math.acos(tmp))
        t = _m2pi(a - math.atan2(ca - cb, D - sa + sb) + p / 2)
        words.append(("RLR", t, p, _m2pi(a - b - t + p)))
    tmp = (6 - D * D + 2 * cab + 2 * D * (sb - sa)) / 8
    if abs(tmp) <= 1:
        p = _m2pi(2 * math.pi - math.acos(tmp))
        t = _m2pi(-a - math.atan2(ca - cb, D + sa - sb) + p / 2)
        words.append(("LRL", t, p, _m2pi(b - a - t + p)))
    out = []
    for name, *segs in words:
        out.append((r * sum(segs), name, segs))
    out.sort(key=lambda w: w[0])
    return [(length, lambda name=name, segs=segs: _sample(q0, name, segs, r)) for length, name, segs in out]


def _sample(q0, name: str, segs, r: float) -> list[tuple[float, float, float]]:
    x, y, h = q0
    pts = []
    for kind, s in zip(name, segs):
        length = s * r
        n = max(1, int(length / STEP))
        ds = length / n
        for _ in range(n):
            if kind == "S":
                x, y = x + ds * math.cos(h), y + ds * math.sin(h)
            else:
                k = 1 if kind == "L" else -1
                dh = k * ds / r
                cx, cy = x - k * r * math.sin(h), y + k * r * math.cos(h)
                h += dh
                x, y = cx + k * r * math.sin(h), cy - k * r * math.cos(h)
            pts.append((x, y, h))
    return pts


# ---------------------------------------------------------------- A*
def astar(g: Grid, a, b) -> list[tuple[float, float]] | None:
    F = g.F
    s, t = g.cell(*a), g.cell(*b)
    s = _nearest_free(F, s)
    if s is None or not (0 <= t[0] < F.shape[0] and 0 <= t[1] < F.shape[1]) or not F[t]:
        return None
    nbrs = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1), (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414),
            (1, 1, 1.414)]
    openq = [(0.0, s)]
    cost = {s: 0.0}
    came = {}
    while openq:
        _, u = heapq.heappop(openq)
        if u == t:
            break
        for dr, dc, w in nbrs:
            v = (u[0] + dr, u[1] + dc)
            if 0 <= v[0] < F.shape[0] and 0 <= v[1] < F.shape[1] and F[v]:
                # prefer the middle of passages a little
                nc = cost[u] + w * (1 + 0.5 * max(0.0, 0.4 - g.dt[v] * g.res))
                if nc < cost.get(v, 1e18):
                    cost[v], came[v] = nc, u
                    heapq.heappush(openq, (nc + math.hypot(v[0] - t[0], v[1] - t[1]), v))
    if t not in came and t != s:
        return None
    cells = [t]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    pts = [g.world(*c) for c in reversed(cells)]
    # shortcut: keep the furthest point visible in the clearance map
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not g.path_ok(_seg(pts[i], pts[j])):
            j -= 1
        out.append(pts[j])
        i = j
    dense = []
    for p, q in zip(out, out[1:]):
        dense += _seg(p, q)
    return dense


def _seg(p, q):
    d = math.dist(p, q)
    n = max(1, int(d / STEP))
    return [(p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n) for i in range(1, n + 1)]


def _nearest_free(F, c):
    if 0 <= c[0] < F.shape[0] and 0 <= c[1] < F.shape[1] and F[c]:
        return c
    for rad in range(1, 8):
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                v = (c[0] + dr, c[1] + dc)
                if 0 <= v[0] < F.shape[0] and 0 <= v[1] < F.shape[1] and F[v]:
                    return v
    return None


# ---------------------------------------------------------------- route
def next_leg(g: Grid, pose, lanes: list[dict], cell: int | None):
    """(lane index, reversed?, connection points, lane points) of the cheapest next lane."""
    best = None
    pool = [i for i, l in enumerate(lanes) if l["cell"] == cell] or list(range(len(lanes)))
    # nearest few by straight distance; Dubins + collision check only for those
    cands = []
    for i in pool:
        p = lanes[i]["pts"]
        if lanes[i].get("closed"):
            k = int(np.argmin(np.hypot(p[:, 0] - pose[0], p[:, 1] - pose[1])))
            for rev in (False, True):
                cands.append((math.dist(pose[:2], p[k]), i, (rev, k)))
            continue
        for rev in (False, True):
            q = p[::-1] if rev else p
            cands.append((math.dist(pose[:2], q[0]), i, rev))
    cands.sort(key=lambda c: c[0])
    for _, i, rev in cands[:24]:
        q = ordered(lanes[i], rev)
        h = math.atan2(q[1][1] - q[0][1], q[1][0] - q[0][0])
        for length, sample in dubins(pose, (q[0][0], q[0][1], h), R_TURN)[:4]:
            if best is not None and length >= best[0]:
                break
            pts = sample()
            if g.path_ok(pts):
                best = (length, i, rev, [(x, y) for x, y, _ in pts], "turn")
                break
    if best is None:            # transit by A* to the nearest lane start that A* reaches
        for _, i, rev in cands[:6]:
            q = ordered(lanes[i], rev)
            path = astar(g, pose[:2], tuple(q[0]))
            if path:
                # A* starts at the nearest clear cell, which may be a little way off when the robot
                # is tucked in by furniture: drive straight there first
                path = _seg(pose[:2], path[0]) + path
                best = (len(path) * STEP, i, rev, path, "transit")
                break
    if best is None:
        return None
    _, i, rev, conn, kind = best
    return i, conn, [tuple(p) for p in ordered(lanes[i], rev)], kind


def ordered(item: dict, how) -> np.ndarray:
    """A lane's points in the chosen direction; a loop's from entry point k round to it again."""
    p = item["pts"]
    if item.get("closed"):
        rev, k = how
        q = np.vstack([p[k:], p[:k + 1]])
        if rev:
            q = np.vstack([p[k::-1], p[:k:-1], p[k:k + 1]])
        return q
    return p[::-1] if how else p


def plan_all(g: Grid, pose, lanes: list[dict]):
    lanes = [dict(l) for l in lanes]
    legs, cell = [], None
    while lanes:
        leg = next_leg(g, pose, lanes, cell)
        if leg is None:
            break
        i, conn, lane, kind = leg
        legs.append((conn, lane, kind))
        cell = lanes[i]["cell"]
        lanes.pop(i)
        h = math.atan2(lane[-1][1] - lane[-2][1], lane[-1][0] - lane[-2][0])
        pose = (lane[-1][0], lane[-1][1], h)
    return legs, len(lanes)


def draw(g: Grid, legs, start, out: Path, done=None) -> None:
    from PIL import Image, ImageDraw
    sc = 4
    H, W = g.F.shape
    base = np.where(g.free_map, 255, 90).astype(np.uint8)
    base = np.where(g.free_map & ~g.F, 225, base)
    rgb = np.stack([base] * 3, -1)[::-1]
    im = Image.fromarray(rgb).resize((W * sc, H * sc), Image.NEAREST)
    d = ImageDraw.Draw(im)

    def px(x, y):
        return (x - g.ox) / g.res * sc, (H - (y - g.oy) / g.res) * sc
    for conn, lane, kind in legs:
        if len(conn) > 1:
            d.line([px(*p) for p in conn], fill=(230, 140, 0) if kind == "turn" else (200, 0, 200), width=1)
        d.line([px(*p) for p in lane], fill=(0, 110, 230), width=max(1, int(HEAD_W / g.res * sc * 0.6)))
    x, y = px(*start[:2])
    d.ellipse([x - 6, y - 6, x + 6, y + 6], fill=(0, 170, 0))
    im.save(out)


# ---------------------------------------------------------------- driving
def relocalize(node, g: Grid, scan, pose, search=0.4, ang=12.0, everywhere=False):
    """Match scan to the map near pose (or over the whole map); (x, y, yaw, rms m, inlier fraction)."""
    blocked = ~g.free_map
    dt = _distance(~blocked) * g.res
    pts = np.array([(r * math.cos(scan.angle_min + i * scan.angle_increment) + LASER_X,
                     r * math.sin(scan.angle_min + i * scan.angle_increment))
                    for i, r in enumerate(scan.ranges) if MIN_RANGE < r < scan.range_max])
    pts = pts[::max(1, len(pts) // 300)]

    def cost(x, y, h):
        c, s = math.cos(h), math.sin(h)
        X, Y = x + pts[:, 0] * c - pts[:, 1] * s, y + pts[:, 0] * s + pts[:, 1] * c
        ci, ri = ((X - g.ox) / g.res).astype(int), ((Y - g.oy) / g.res).astype(int)
        ok = (ci >= 0) & (ci < dt.shape[1]) & (ri >= 0) & (ri < dt.shape[0])
        d = np.where(ok, dt[np.clip(ri, 0, dt.shape[0] - 1), np.clip(ci, 0, dt.shape[1] - 1)], 0.3)
        return np.minimum(d, 0.3)
    starts = []
    if everywhere:              # every 0.1 m of free floor x every 3 deg, then refine the best few
        fr, fc = np.nonzero(g.free_map)
        keep = (fr % 2 == 0) & (fc % 2 == 0)
        cx, cy = g.ox + (fc[keep] + 0.5) * g.res, g.oy + (fr[keep] + 0.5) * g.res
        sub = pts[::max(1, len(pts) // 150)]
        for h in np.radians(np.arange(0, 360, 3)):
            c, s_ = math.cos(h), math.sin(h)
            X = cx[:, None] + (sub[:, 0] * c - sub[:, 1] * s_)[None]
            Y = cy[:, None] + (sub[:, 0] * s_ + sub[:, 1] * c)[None]
            ci, ri = ((X - g.ox) / g.res).astype(int), ((Y - g.oy) / g.res).astype(int)
            ok = (ci >= 0) & (ci < dt.shape[1]) & (ri >= 0) & (ri < dt.shape[0])
            d = np.where(ok, dt[np.clip(ri, 0, dt.shape[0] - 1), np.clip(ci, 0, dt.shape[1] - 1)], 0.3)
            v = np.mean(np.minimum(d, 0.3) ** 2, 1)
            k = int(np.argmin(v))
            starts.append((float(v[k]), cx[k], cy[k], h))
        starts = sorted(starts)[:8]
    else:
        for dx in np.arange(-search, search + 1e-6, 0.1):
            for dy in np.arange(-search, search + 1e-6, 0.1):
                for dh in np.radians(np.arange(-ang, ang + 1e-6, 3)):
                    q = (pose[0] + dx, pose[1] + dy, pose[2] + dh)
                    starts.append((float(np.mean(cost(*q) ** 2)), *q))
        starts = sorted(starts)[:1]
    results = [_refine(cost, b) for b in starts]
    best = min(results)
    c = cost(*best[1:])
    return best[1], best[2], wrap(best[3]), math.sqrt(best[0]), float(np.mean(c < 0.05))


def _refine(cost, best):
    for st, sa in ((0.04, 1.5), (0.02, 0.7), (0.01, 0.3)):
        improved = True
        while improved:
            improved = False
            for ddx, ddy, dda in ((st, 0, 0), (-st, 0, 0), (0, st, 0), (0, -st, 0), (0, 0, sa), (0, 0, -sa)):
                q = (best[1] + ddx, best[2] + ddy, best[3] + math.radians(dda))
                v = float(np.mean(cost(*q) ** 2))
                if v < best[0]:
                    best, improved = (v, *q), True
    return best


class Driver:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from move import init_ros
        init_ros()
        self.rclpy, self.Twist, self.PWC = rclpy, Twist, PoseWithCovarianceStamped
        self.node = rclpy.create_node("lidarbot_clean")
        self.pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.init_pub = self.node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        from geometry_msgs.msg import Vector3
        self.Vector3 = Vector3
        self.ptz_pub = self.node.create_publisher(Vector3, "/cmd_ptz_angle", 10)
        self.scan = None
        self.odom = None
        self.last_v = 0.0
        from nav_msgs.msg import Odometry
        self.node.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", self._odom, 10)
        # callbacks in their own thread: spin_once() per control tick handled one message a tick and
        # fell seconds behind on a loaded Pi (2026-12-21: pose frozen while the robot drove 16 cm)
        import threading
        from rclpy.executors import SingleThreadedExecutor
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self.node, spin_thread=True)   # own thread: /tf is busy

    def _scan(self, m):
        self.scan = m

    def _odom(self, m):
        self.odom = m

    def spin(self, t=0.0):
        time.sleep(t)           # callbacks run in the executor thread

    def _tf2d(self, parent, child, wait):
        end = time.monotonic() + wait
        while True:
            try:
                t = self.tf.lookup_transform(parent, child, self.rclpy.time.Time())
                break
            except Exception:
                if time.monotonic() > end:
                    raise
                time.sleep(0.05)
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def odom_pose(self, wait: float = 1.0):
        """Latest /odom (the EKF's), straight from the topic."""
        end = time.monotonic() + wait
        while self.odom is None:
            if time.monotonic() > end:
                raise RuntimeError("no /odom")
            time.sleep(0.05)
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def pose(self, wait: float = 1.0):
        """map pose: AMCL's latest map -> odom composed with the latest odom -> base_footprint."""
        mx, my, mh = self._tf2d("map", "odom", wait)
        ox, oy, oh = self.odom_pose(wait)
        c, s_ = math.cos(mh), math.sin(mh)
        return mx + ox * c - oy * s_, my + ox * s_ + oy * c, wrap(mh + oh)

    def aim_camera(self):
        m = self.Vector3()
        m.x, m.y = 0.0, CAM_TILT
        self.ptz_pub.publish(m)

    def wait_ready(self, timeout=40.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.1)
            try:
                if self.scan is not None:
                    return self.pose()
            except Exception:
                pass
        raise SystemExit("no /scan or map -> base_footprint TF (is nav:=true running?)")

    def set_pose(self, x, y, h):
        m = self.PWC()
        m.header.frame_id = "map"
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.03 ** 2
        cov[35] = math.radians(3) ** 2
        m.pose.covariance = cov
        for _ in range(3):
            self.init_pub.publish(m)
            self.spin(0.2)
            time.sleep(0.2)

    def send(self, v=0.0, w=0.0):
        m = self.Twist()
        m.linear.x, m.angular.z = v, w
        self.pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.send()
            time.sleep(0.05)

    def back_off(self, dist=BACKOFF_M, speed=0.05):
        start = self.odom_pose()
        end = time.monotonic() + dist / speed * 2 + 1
        while time.monotonic() < end:
            p = self.odom_pose()
            if math.dist(p[:2], start[:2]) >= dist:
                break
            self.send(-speed, 0.0)
            time.sleep(0.05)
        self.stop()

    def ahead(self):
        """(clearance m ahead in a body-wide corridor, the blocking points in the robot frame)."""
        s = self.scan
        best, hits = math.inf, []
        for i, r in enumerate(s.ranges):
            if not (MIN_RANGE < r < s.range_max):
                continue
            a = s.angle_min + i * s.angle_increment
            x, y = r * math.cos(a) + LASER_X, r * math.sin(a)
            if x > 0 and abs(y) < CORRIDOR:
                best = min(best, x)
                if x < STOP_DIST + 0.1:
                    hits.append((x, y))
        return best, hits

    def follow(self, path, log, label, t0, g=None, cam=None) -> tuple[str, int]:
        """Pure pursuit along path; ('done' | 'blocked' | 'replan' | 'stuck' | 'lost', index reached)."""
        i, period, nxt = 0, 1 / 20, time.monotonic()
        blocked_since = None
        trail = []                      # (time, odom x, odom y, commanded v)
        limit = time.monotonic() + 3 * len(path) * STEP / SPEED + 30
        while True:
            self.spin(0.0)
            try:
                x, y, yaw = self.pose()
            except Exception:
                self.send()
                return "lost", i
            while i + 1 < len(path) and math.dist((x, y), path[i + 1]) <= math.dist((x, y), path[i]) + 1e-9:
                i += 1
            if i >= len(path) - 2 and math.dist((x, y), path[-1]) < 0.06:
                return "done", i
            if math.dist((x, y), path[i]) > 0.35 or time.monotonic() > limit:
                self.send()
                return "lost", i
            j = i
            while j + 1 < len(path) and math.dist((x, y), path[j]) < LOOKAHEAD:
                j += 1
            tx, ty = path[j]
            alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
            ld = max(math.dist((x, y), (tx, ty)), 0.05)
            v = SPEED if abs(alpha) < math.radians(45) else SLOW
            w = max(-W_MAX, min(W_MAX, 2 * SPEED * math.sin(alpha) / ld))
            if cam is not None and g is not None:
                new = [p for p in cam.take() if g.ok(*p, need=0.10)]    # known walls are in the map already
                if new:
                    g.add_obstacle(new)
                    ahead_pts = path[i:i + int(CHECK_AHEAD / STEP)]
                    if not g.path_ok(ahead_pts, CLEAR - 0.03):
                        self.send()
                        self.hits = []
                        log.writerow([f"{time.monotonic() - t0:.2f}", f"{x:.3f}", f"{y:.3f}", f"{yaw:.3f}",
                                      label + ":camera", "0", "0", ""])
                        return "replan", i
            try:
                ox, oy, _ = self.odom_pose(0.2)
                now = time.monotonic()
                trail = [p for p in trail if now - p[0] <= STALL_S] + [(now, ox, oy, self.last_v)]
                if (now - trail[0][0] >= STALL_S - 0.1 and all(p[3] >= SPEED - 1e-6 for p in trail)
                        and math.dist(trail[0][1:3], (ox, oy)) < STALL_M):
                    self.send()
                    self.hits = [(x + 0.18 * math.cos(yaw) - dy * math.sin(yaw), y + 0.18 * math.sin(yaw)
                                  + dy * math.cos(yaw)) for dy in (-0.08, 0.0, 0.08)]
                    return "stuck", i
            except Exception:
                pass
            clear, hits = self.ahead()
            if clear < STOP_DIST:
                v = w = 0.0
                blocked_since = blocked_since or time.monotonic()
                if time.monotonic() - blocked_since > HOLD_S:
                    self.send()
                    self.hits = [(x + hx * math.cos(yaw) - hy * math.sin(yaw),
                                  y + hx * math.sin(yaw) + hy * math.cos(yaw)) for hx, hy in hits]
                    return "blocked", i
            else:
                blocked_since = None
            self.send(v, w)
            self.last_v = v
            log.writerow([f"{time.monotonic() - t0:.2f}", f"{x:.3f}", f"{y:.3f}", f"{yaw:.3f}", label,
                          f"{v:.3f}", f"{w:.3f}", f"{min(clear, 9.99):.2f}"])
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))


class FloorCam:
    """MJPEG stream -> floor_obstacles.detect() in a thread; obstacle points in the map frame."""

    def __init__(self, driver: Driver):
        import threading
        from floor_obstacles import Camera, FloorModel, pitch_for_tilt
        k = np.array([[CAM_FX, 0, 320], [0, CAM_FX, 240], [0, 0, 1]], np.float64)
        self.cam = Camera(k, np.zeros(5), pitch_for_tilt(CAM_TILT))
        self.model = FloorModel()
        self.d = driver
        self.lock = threading.Lock()
        self.pending: list[tuple[float, float]] = []
        self.frames = self.hits = 0
        self.error = None
        self.aimed_at = time.monotonic()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import cv2
        from floor_obstacles import detect
        try:
            cap = cv2.VideoCapture(CAM_URL)
            while True:
                ok, frame = cap.read()
                if not ok:
                    time.sleep(0.5)
                    cap = cv2.VideoCapture(CAM_URL)
                    continue
                if time.monotonic() - self.aimed_at < 1.5 or frame.shape[:2] != (480, 640):
                    continue
                if time.monotonic() - getattr(self, "last", 0.0) < 0.33:     # ~3 Hz: CPU for the control loop
                    continue
                self.last = time.monotonic()
                try:
                    x, y, h = self.d.pose(0.2)
                except Exception:
                    continue
                det, _ = detect(frame, self.cam, self.model)
                self.frames += 1
                if self.frames <= CAM_WARMUP:
                    continue
                near = [(fx, fy) for fx, fy in det.obstacles if fx < CAM_RANGE]
                if near:
                    self.hits += 1
                    c, s_ = math.cos(h), math.sin(h)
                    with self.lock:
                        self.pending += [(x + fx * c - fy * s_, y + fx * s_ + fy * c) for fx, fy in near]
        except Exception as e:          # keep driving on the lidar alone
            self.error = repr(e)

    def take(self) -> list[tuple[float, float]]:
        with self.lock:
            out, self.pending = self.pending, []
        return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", action="store_true", help="relocalize and plan only")
    ap.add_argument("--map", type=Path, default=MAP)
    ap.add_argument("--no-camera", action="store_true", help="lidar and stall detection only")
    ap.add_argument("--start", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                    help="plan from this pose without ROS (for previews)")
    args = ap.parse_args()
    g = Grid(args.map)
    lanes0 = make_lanes(g)
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    if args.start:
        pose = (args.start[0], args.start[1], math.radians(args.start[2]))
        legs, left = plan_all(g, pose, lanes0)
        report(g, legs, left, pose, lanes0)
        return
    d = Driver()
    try:
        pose = d.wait_ready()
        x, y, h, rms, inl = relocalize(d, g, d.scan, pose)
        near = (x, y, h)
        if inl < 0.7 or rms > 0.06:
            print(f"AMCL looks off (match near it: rms {rms * 100:.1f} cm, {inl * 100:.0f}%); searching the whole map")
            x, y, h, rms, inl = relocalize(d, g, d.scan, pose, everywhere=True)
            # furniture that isn't in the map lowers the score; the same answer from both searches
            # (near AMCL and over the whole map) is good enough
            if math.dist(near[:2], (x, y)) < 0.2 and abs(wrap(near[2] - h)) < math.radians(15) and inl >= 0.55:
                rms, inl = min(rms, 0.06), max(inl, 0.7)
        print(f"AMCL {pose[0]:.2f} {pose[1]:.2f} {math.degrees(pose[2]):.0f} deg; scan match {x:.2f} {y:.2f} "
              f"{math.degrees(h):.0f} deg, rms {rms * 100:.1f} cm, {inl * 100:.0f}% within 5 cm")
        # furniture that isn't in the map (couch, ramp) lowers the inlier share; a tight fit on the rest
        # is still a sure match (2026-12-21: 64-66% at rms 5 cm by the couch, checked by eye)
        if inl < 0.6 or rms > 0.055:
            raise SystemExit("the scan doesn't match the map well enough here; not starting")
        if math.dist(pose[:2], (x, y)) > 0.05 or abs(wrap(pose[2] - h)) > math.radians(3):
            d.set_pose(x, y, h)
            end = time.monotonic() + 5
            while time.monotonic() < end:
                d.spin(0.1)
                pose = d.pose()
                if math.dist(pose[:2], (x, y)) < 0.05:
                    break
            print(f"set AMCL to the match; now {pose[0]:.2f} {pose[1]:.2f} {math.degrees(pose[2]):.0f} deg")
            if math.dist(pose[:2], (x, y)) > 0.08:
                raise SystemExit("AMCL didn't take the new pose; not starting")
        legs, left = plan_all(g, pose, lanes0)
        report(g, legs, left, pose, lanes0)
        if args.plan:
            return
        cam = None
        if not args.no_camera:
            for _ in range(5):
                d.aim_camera()
                time.sleep(0.1)
            cam = FloorCam(d)
            time.sleep(4)
            print(f"camera: {cam.frames} frames in 4 s{', ' + cam.error if cam.error else ''}")
        run(d, g, lanes0, cam)
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        d.stop()


def report(g, legs, left, pose, lanes0):
    lane_m = sum(len(l) for _, l, _ in legs) * STEP
    conn_m = sum(len(c) for c, _, _ in legs) * STEP
    area = lane_m * LANE
    print(f"{len(lanes0)} lanes in {len({l['cell'] for l in lanes0})} cells; route {lane_m:.0f} m of lanes "
          f"(~{area:.1f} m2) + {conn_m:.0f} m of turns/transits, ~{(lane_m + conn_m) / SPEED / 60:.0f} min; "
          f"{left} lanes unreachable")
    out = LOG_DIR / "clean_plan.png"
    draw(g, legs, pose, out)
    print(f"plan picture: {out}")


def run(d: Driver, g: Grid, lanes0, cam=None) -> None:
    lanes = [dict(l) for l in lanes0]
    name = LOG_DIR / time.strftime("clean_%Y%m%dT%H%M%SZ.csv", time.gmtime())
    t0 = time.monotonic()
    swept = skipped = 0.0
    cell = None
    with open(name, "w", newline="") as f:
        log = csv.writer(f)
        log.writerow(["t", "x", "y", "yaw", "leg", "v", "w", "clear"])
        n = 0
        while lanes:
            pose = d.pose()
            leg = next_leg(g, pose, lanes, cell)
            if leg is None:
                print(f"no way to the remaining {len(lanes)} lanes from here")
                break
            i, conn, lane, kind = leg
            n += 1
            cell = lanes[i]["cell"]
            item = lanes.pop(i)
            for part, path in (("conn", conn), ("lane", lane)):
                if len(path) < 2:
                    continue
                if cam is not None and n % 5 == 0:
                    d.aim_camera()          # in case the gamepad moved it
                res, k = d.follow(path, log, f"{n}:{part}:{kind}", t0, g, cam)
                if res == "done":
                    if part == "lane":
                        swept += len(path) * STEP
                    continue
                d.stop()
                if part == "lane":
                    swept += k * STEP
                if res == "blocked":
                    g.add_obstacle(d.hits)
                    print(f"leg {n}: blocked, routing round it")
                elif res == "replan":
                    print(f"leg {n}: camera saw something low on the path, routing round it")
                elif res == "stuck":
                    g.add_obstacle(d.hits)
                    print(f"leg {n}: stuck (wheels turning, not moving), backing off {BACKOFF_M:.2f} m")
                    d.back_off()
                elif res == "lost":
                    print(f"leg {n}: off the path ({part}), replanning")
                rest = np.array(lane[k:] if part == "lane" else lane)
                tries = item.get("tries", 0) + 1
                if tries > 2:
                    print(f"leg {n}: giving up on that stretch ({len(rest) * STEP:.1f} m)")
                    skipped += len(rest) * STEP
                    break
                for p in split_lane(g, rest):
                    lanes.append(dict(cell=cell, pts=p, tries=tries))
                skipped += max(0, len(rest) * STEP - sum(len(p) for p in split_lane(g, rest)) * STEP)
                break
            if n % 10 == 0:
                el = (time.monotonic() - t0) / 60
                camtxt = f", camera {cam.frames} frames / {cam.hits} with obstacles" if cam else ""
                print(f"{el:.1f} min: {n} legs, {swept:.1f} m swept, {len(lanes)} to go{camtxt}")
    print(f"finished in {(time.monotonic() - t0) / 60:.1f} min: {swept:.0f} m of lanes (~{swept * LANE:.1f} m2), "
          f"{skipped:.1f} m skipped round obstacles; log {name}")


if __name__ == "__main__":
    code = 0
    try:
        main()
    except SystemExit as e:
        code = e.code if isinstance(e.code, int) else (print(e.code) or 1)
    finally:
        sys.stdout.flush()
        os._exit(code)          # the TF listener's and camera's threads would keep the process alive
