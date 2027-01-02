"""Vented sensor box for the top plate's rear-right corner (beside the lidar tower).

Holds the GY-BME280 (11.6 x 15.3 mm purple board) on two M2 posts. Fixing uses only what
is already on the rover:
  - the rear-right standoff screw at (60, -43) passes through a counterbored hole in the floor
    (replace it with a screw ~2 mm longer);
  - a key under the floor drops into the existing 15 x 34 mm top-plate slot at x 36..51,
    z -31.5..2.8, so the box can't rotate.
The BME280's pin row sits over a small opening through the key: Dupont connectors push on
from below and the wires drop straight through the slot into the space between the plates.

STEP axes: x lateral (+ = right), y up, z forward. Top plate upper face is y = 0.
Usage: .venv/bin/python cad/sensor_box.py -> cad/out/sensor_box_base.stl, sensor_box_lid.stl
"""
from pathlib import Path

import cadquery as cq

import side_panels as P

OUT = Path(__file__).resolve().parent / "out"

# --- Parameters (mm) -------------------------------------------------------------------
EDGE_INSET = 2.5          # box stays this far inside the top plate's edge
BOX_X_MIN = 33.5          # clear of the lidar tower post at (29, -13.5), Ø4.6
BOX_Z = (-54.0, 4.0)      # front end stays behind the tyre (z ~22)
CORNER_R = 3.0
FLOOR = 3.0
WALL = 2.0
INNER_H = 18.0            # floor top to lid underside
LID_T = 2.0
LID_LIP_DEPTH = 3.0
LID_LIP_T = 1.2
LID_CLEARANCE = 0.1       # per side, lip to wall (0.2 printed loose: no grip)

SCREW = dict(x=60.0, z=-43.0, hole=3.4, cbore_d=6.6, cbore_depth=1.6)   # existing M3 standoff screw
SLOT = dict(x0=36.0, x1=51.0, z0=-31.5, z1=2.8)                       # existing top-plate slot
PLATE_T = 2.0
KEY_CLEARANCE = 0.3       # per side in the slot
KEY_DEPTH = PLATE_T - 0.2

# GY-BME280: 11.6 (x) x 15.3 (z); pin row along the left long edge, 1.6 mm in;
# two holes 9.3 mm in from that edge, 2.5 mm from each end (10.3 mm apart).
BME = dict(w=11.6, l=15.3, pin_x=1.6, hole_x=9.3, hole_end=2.5)
PIN_ROW_X = 46.5                          # pin row over the slot; posts land on solid floor beside it
# Motor wires come up through the slot and run to the lidar stack: the floor has a hole matching the
# top-plate slot exactly, and the inboard wall (nearest the lidar tower) has a rectangular opening so
# the cables and their connectors pass straight out.
WALL_OPENING = dict(z=(-31.5, -2.5), h=10.0)          # in the inboard wall, from the floor up
# Anti-twist: snap clips (like the panel clips) on both lidar tower standoffs (Ø4.2 at x 29,
# z -13.5 and -62.5), openings facing the tower: set the box down ~5 mm outboard and slide it in.
# Arms stay floor-height so they pass under the inboard wall opening.
LIDAR_POSTS = dict(x=29.0, z=(-13.5, -62.5), r=2.1, clear=0.15, wall=1.8, opening=3.4, clip_h=7.0,
                   arm_w=4.0, arm_h=FLOOR)
PIN_ROW_Z = (SLOT["z0"] + SLOT["z1"]) / 2
CONNECTOR_HOLE = (4.6, 17.5)              # 1x6 Dupont housing is 2.5 x 15.2
POST_H = 5.0
POST_D = 4.5
POST_PILOT = 1.7                          # M2 self-tapping screw

VENT_H, VENT_PITCH = 2.0, 4.0


def slot_points(index=2):
    """Outline of a top-plate slot (index 2 = right, 3 = left) as (x, z) points, duplicates removed."""
    import json
    raw = json.load(open(Path(__file__).resolve().parent / "yahboom" / "plates.json"))["top"]["cutouts"][index]["points"]
    pts = []
    for q in raw:
        if not pts or abs(q[0] - pts[-1][0]) + abs(q[1] - pts[-1][1]) > 1e-3:
            pts.append((q[0], q[1]))
    if abs(pts[0][0] - pts[-1][0]) + abs(pts[0][1] - pts[-1][1]) < 1e-3:
        pts.pop()
    return pts


def slot_key(index=2, clearance=None, depth=None):
    """Key that drops into the slot: its real (slanted-end) outline, shrunk by the clearance."""
    clearance = KEY_CLEARANCE if clearance is None else clearance
    depth = KEY_DEPTH if depth is None else depth
    w = cq.Workplane("XZ").polyline(slot_points(index)).close().val()     # XZ: local y = global +z
    w = w.offset2D(-clearance)[0]
    return cq.Workplane("XZ").add(w).toPending().extrude(depth).val()      # extrudes toward -y (into the slot)


def slot_openings(base, index=2):
    """Floor hole = the top-plate slot outline; rectangular opening in the inboard wall beside it."""
    hole = cq.Workplane("XZ", origin=(0, FLOOR + 1, 0)).polyline(slot_points(index)).close().extrude(FLOOR + 6).val()
    base = base.cut(hole)
    o = WALL_OPENING
    return base.cut(P.box(BOX_X_MIN - 1, BOX_X_MIN + WALL + 1, FLOOR, FLOOR + o["h"], o["z"][0], o["z"][1]))


def add_standoff_lips(base):
    """Snap clips on the two lidar standoffs, openings toward the tower (-x here), on floor-height arms."""
    q = LIDAR_POSTS; ri = q["r"] + q["clear"]; ro = ri + q["wall"]
    for pz in q["z"]:
        ring = cq.Solid.makeCylinder(ro, q["clip_h"], cq.Vector(q["x"], 0.0, pz), cq.Vector(0, 1, 0))
        ring = ring.cut(cq.Solid.makeCylinder(ri, q["clip_h"] + 2, cq.Vector(q["x"], -1, pz), cq.Vector(0, 1, 0)))
        ring = ring.cut(P.box(q["x"] - ro - 1, q["x"], -1, q["clip_h"] + 1, pz - q["opening"] / 2, pz + q["opening"] / 2))
        z0, z1 = pz - q["arm_w"] / 2, pz + q["arm_w"] / 2
        if pz < BOX_Z[0] + EDGE_INSET:                       # rear post is behind the box: arm runs back to it
            z1 = BOX_Z[0] + EDGE_INSET + CORNER_R + 1
        arm = P.box(q["x"] + ri + 0.3, BOX_X_MIN + WALL, 0.0, q["arm_h"], z0, z1)
        base = base.fuse(ring).fuse(arm)
    return base


def footprint_prism(top_wire, y0, h, inset):
    region = P.prism_from_wire(top_wire.offset2D(-inset)[0], y0, h)
    clip = P.box(BOX_X_MIN + (inset - EDGE_INSET), 200, y0, y0 + h, BOX_Z[0] + (inset - EDGE_INSET),
                 BOX_Z[1] - (inset - EDGE_INSET))
    s = region.intersect(clip)
    return s


def rounded(solid, r):
    try:
        return cq.Workplane().add(solid).edges("|Y").fillet(r).val()
    except Exception:
        return solid


def build():
    top_w, _ = P.load_plates()
    total_h = FLOOR + INNER_H
    outer = rounded(footprint_prism(top_w, 0.0, total_h, EDGE_INSET), CORNER_R)
    cavity = rounded(footprint_prism(top_w, FLOOR, total_h, EDGE_INSET + WALL), max(0.5, CORNER_R - WALL))
    base = outer.cut(cavity)

    # slot: floor hole + inboard wall opening (motor wires to the lidar stack; BME280 leads drop through too)
    base = slot_openings(base)
    base = add_standoff_lips(base)

    # existing standoff screw: through hole + counterbore from inside the box
    s = SCREW
    base = base.cut(cq.Solid.makeCylinder(s["hole"] / 2, 20, cq.Vector(s["x"], -5, s["z"]), cq.Vector(0, 1, 0)))
    base = base.cut(cq.Solid.makeCylinder(s["cbore_d"] / 2, 20, cq.Vector(s["x"], FLOOR - s["cbore_depth"], s["z"]),
                                          cq.Vector(0, 1, 0)))

    # BME280 posts
    board_x0 = PIN_ROW_X - BME["pin_x"]
    hx = board_x0 + BME["hole_x"]
    half = BME["l"] / 2 - BME["hole_end"]
    for hz in (PIN_ROW_Z - half, PIN_ROW_Z + half):
        post = cq.Solid.makeCylinder(POST_D / 2, POST_H + 0.01, cq.Vector(hx, FLOOR - 0.01, hz), cq.Vector(0, 1, 0))
        pilot = cq.Solid.makeCylinder(POST_PILOT / 2, POST_H + 1, cq.Vector(hx, FLOOR, hz), cq.Vector(0, 1, 0))
        base = base.fuse(post).cut(pilot)

    # cross-ventilation: outer (+x) wall and front (+z) wall, kept below the lid lip
    v_top = FLOOR + INNER_H - LID_LIP_DEPTH - 1.5
    v_bot = FLOOR + 2.0
    y = v_bot
    while y + VENT_H <= v_top:
        base = base.cut(P.box(66, 120, y, y + VENT_H, -36, -4))          # outer side wall
        base = base.cut(P.box(42, 66, y, y + VENT_H, BOX_Z[1] - 8, 40))   # front wall
        y += VENT_PITCH

    # lid: plate + locating lip that drops inside the walls
    lid = rounded(footprint_prism(top_w, total_h, LID_T, EDGE_INSET), CORNER_R)
    lip_outer = rounded(footprint_prism(top_w, total_h - LID_LIP_DEPTH, LID_LIP_DEPTH + 0.01,
                                        EDGE_INSET + WALL + LID_CLEARANCE), max(0.5, CORNER_R - WALL))
    lip_inner = footprint_prism(top_w, total_h - LID_LIP_DEPTH - 1, LID_LIP_DEPTH + 2,
                                EDGE_INSET + WALL + LID_CLEARANCE + LID_LIP_T)
    lid = lid.fuse(lip_outer.cut(lip_inner))
    return base.clean(), lid.clean(), (hx, PIN_ROW_Z, half, board_x0)


def to_print(solid, flip=False):
    s = solid.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90)       # STEP +y -> print +Z
    if flip:
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, lid, (hx, hz, half, bx0) = build()
    cq.exporters.export(base, str(OUT / "sensor_box_base_in_place.step"))
    cq.exporters.export(lid, str(OUT / "sensor_box_lid_in_place.step"))
    for name, s, flip in (("sensor_box_base", base, False), ("sensor_box_lid", lid, True)):
        p = to_print(s, flip)
        P.export_stl(p, OUT / f"{name}.stl")
        bb = p.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {s.Volume() / 1000:.1f} cm³")
    print(f"BME280 board spans x {bx0:.1f}..{bx0 + BME['w']:.1f}, z {hz - BME['l'] / 2:.1f}..{hz + BME['l'] / 2:.1f}; "
          f"posts at x {hx:.1f}, z {hz - half:.1f} / {hz + half:.1f}")


if __name__ == "__main__":
    # library for cad/right_box.py (BME280 + display in the right box); kept runnable for debugging
    print("note: the printable parts now come from cad/right_box.py")
    main()
