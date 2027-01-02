"""Left power box: hides the battery wiring, top plate rear corner on the rover's LEFT (+x in the STEP).

The lidar stack's bottom board has its DC barrel jack on this edge (x 18.7..32.2, y 26.6..37.6,
z -27.7..-18.7, socket facing +x, centre ~33 mm above the top plate), right beside the box and over
the top-plate slot. The battery leads come up through the slot (floor hole matching it) and the DC
plug goes straight out through the inboard wall into the jack. (The INA228 lives under the top plate.) The
inboard wall is open across the slot from the floor to just under the lid (motor wires use it too).
Base shares the right box's details: slot hole, snap clips on both lidar standoffs, hold-down on the
rear-left standoff screw (~2 mm longer).
Usage: .venv/bin/python cad/left_box.py -> cad/out/left_box_base.stl, left_box_lid.stl
"""
from pathlib import Path

import cadquery as cq

import side_panels as P
import sensor_box as S

OUT = Path(__file__).resolve().parent / "out"

FLOOR = S.FLOOR
INNER_H = 41.0                       # walls to y 44: clears a DC plug in the jack (top ~y 38) plus the cable bend
JACK = dict(x=(18.7, 32.2), y=(26.6, 37.6), z=(-27.7, -18.7))
POWER_OPENING = dict(z=(-31.5, -2.5), top_margin=4.0)      # inboard wall, floor to (top - margin)
# the bottom board has a small slide switch on this edge (lever out to x 33.2 at z -44..-41, y 28..30):
# window in the inboard wall so the box doesn't press on it and it stays reachable with the lid off
SWITCH_WINDOW = dict(z=(-47.5, -37.5), y=(24.0, 34.0))


def build(lid_clearance=S.LID_CLEARANCE):
    top_w, _ = P.load_plates()
    total_h = FLOOR + INNER_H
    outer = S.rounded(S.footprint_prism(top_w, 0.0, total_h, S.EDGE_INSET), S.CORNER_R)
    cavity = S.rounded(S.footprint_prism(top_w, FLOOR, total_h, S.EDGE_INSET + S.WALL), max(0.5, S.CORNER_R - S.WALL))
    base = outer.cut(cavity)
    base = S.slot_openings(base)
    o = POWER_OPENING
    base = base.cut(P.box(S.BOX_X_MIN - 1, S.BOX_X_MIN + S.WALL + 1, FLOOR, total_h - o["top_margin"], o["z"][0], o["z"][1]))
    w = SWITCH_WINDOW
    base = base.cut(P.box(S.BOX_X_MIN - 1, S.BOX_X_MIN + S.WALL + 1, w["y"][0], w["y"][1], w["z"][0], w["z"][1]))
    base = S.add_standoff_lips(base)

    s = S.SCREW
    base = base.cut(cq.Solid.makeCylinder(s["hole"] / 2, 20, cq.Vector(s["x"], -5, s["z"]), cq.Vector(0, 1, 0)))
    base = base.cut(cq.Solid.makeCylinder(s["cbore_d"] / 2, 60, cq.Vector(s["x"], FLOOR - s["cbore_depth"], s["z"]),
                                          cq.Vector(0, 1, 0)))

    # vents high in the outer and front walls 
    y = total_h - 12
    while y + S.VENT_H <= total_h - S.LID_LIP_DEPTH - 1.5:
        base = base.cut(P.box(66, 120, y, y + S.VENT_H, -36, -4))
        base = base.cut(P.box(42, 66, y, y + S.VENT_H, S.BOX_Z[1] - 8, 40))
        y += S.VENT_PITCH

    lid = S.rounded(S.footprint_prism(top_w, total_h, S.LID_T, S.EDGE_INSET), S.CORNER_R)
    lip_o = S.rounded(S.footprint_prism(top_w, total_h - S.LID_LIP_DEPTH, S.LID_LIP_DEPTH + 0.01,
                                        S.EDGE_INSET + S.WALL + lid_clearance), max(0.5, S.CORNER_R - S.WALL))
    lip_i = S.footprint_prism(top_w, total_h - S.LID_LIP_DEPTH - 1, S.LID_LIP_DEPTH + 2,
                              S.EDGE_INSET + S.WALL + lid_clearance + S.LID_LIP_T)
    lid = lid.fuse(lip_o.cut(lip_i))
    return base.clean(), lid.clean(), total_h


def contents(total_h):
    jy = (JACK["y"][0] + JACK["y"][1]) / 2 + 1.0; jz = (JACK["z"][0] + JACK["z"][1]) / 2
    return cq.Solid.makeCylinder(5.0, 24.0, cq.Vector(JACK["x"][1] - 9.0, jy, jz), cq.Vector(1, 0, 0))   # plug + strain relief


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, lid, total_h = build()
    print("valid:", base.isValid(), lid.isValid())
    for name, s, flip in (("left_box_base", base, False), ("left_box_lid", lid, True)):
        cq.exporters.export(s, str(OUT / f"{name}_in_place.step"))
        P.export_stl(S.to_print(s, flip), OUT / f"{name}.stl")
        bb = s.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {s.Volume() / 1000:.1f} cm³")
    plug = contents(total_h)
    cq.exporters.export(plug, str(OUT / "left_box_contents_in_place.step"))
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape as D
    for m, b in (("base", base), ("lid", lid)):
        d = D(plug.wrapped, b.wrapped); d.Perform()
        print(f"  DC plug in the jack to {m}: {d.Value():.2f} mm")
    print(f"box top y {total_h:.1f}, lid top y {total_h + S.LID_T:.1f}")


if __name__ == "__main__":
    main()
