"""Display box for a 1.28" round GC9A01 module (7-pin blue board, ~38 x 45.5 mm), top plate rear-left.

Mirror image of the BME280 box's footprint (x -83.5..-33.5, z -54..4), facing straight up:
  - held down by the rear-left standoff screw at (-60, -43) through a counterbored floor hole
    (screw ~2 mm longer); its floor has a hole matching the top-plate slot beside the lidar tower;
  - the display hangs from the lid: its tear-drop glass press-fits up through a matching opening
    (flush with the lid top) and the PCB rim bears on the lid underside;
  - the header points down; Dupont plugs hang under the tab, leads drop through the slot hole; the
    motor wires come up the same slot and leave through an opening in the inboard wall.
Built on the right side (reusing the BME box footprint), then mirrored to the left.
Usage: .venv/bin/python cad/display_box.py
"""
from pathlib import Path

import cadquery as cq

import side_panels as P
import sensor_box as S

OUT = Path(__file__).resolve().parent / "out"

# GC9A01 module (measure and adjust: listings give 38 x 45.5 mm, no hole drawing)
# user-measured tab: 23 mm wide, holes 19.5 mm apart, ~2.1 mm from the edge, ~2.5 mm between the hole
# edge and the Dupont plugs: M2 screw posts under the lid at the holes, plus a ring centring the glass.
DISP = dict(d=37.6, total_l=45.5, tab_w=23.0, hole_pitch=19.5, hole_in=2.1, hole_d=2.2,
            pcb_t=1.6, glass_t=2.0, window_d=33.5, pin_row_in=2.0, pins=7)
CX = 57.5                    # display centre (right-side build coordinates)
TAB_EDGE_Z = -47.0           # tab edge toward the rear; round part toward the front
# Glass: a circle plus the black flex-cable strip on the pin side, an 11.8 x 4 mm rectangle (4 mm
# measured, length from the pin pitch in a close-up) whose inner corners meet the circle and whose
# flat outer edge is 6 mm from the pin-side PCB edge (measured). Round PCB = glass + 1 mm (measured).
# Checks out: the module's overall length comes to 45.6 mm vs 45.5 in the listing.
import math as _m
GLASS_D = 35.6
STRIP = dict(len=11.8, depth=4.0, from_pcb_edge=6.0)
GLASS_TAB_REACH = STRIP["depth"] - (GLASS_D / 2 - _m.sqrt((GLASS_D / 2) ** 2 - (STRIP["len"] / 2) ** 2))   # ~3.0
CZ = TAB_EDGE_Z + STRIP["from_pcb_edge"] + GLASS_TAB_REACH + GLASS_D / 2

FLOOR = 3.0
WALL = S.WALL
DISP_BACK_Y = 21.0           # board underside; Dupont plugs (~16.5 mm) hang below it
# The board sits in a pocket in the lid's underside; its glass presses up through a matching
# opening and ends GLASS_RECESS below the lid top. The PCB rim bears on the pocket ceiling and two
# M2 self-tappers go up through the tab holes into blind pilots in the lid.
# The glass is round with a squared-off bump toward the pins (-z): the black flex-cable fold, a flat
# edge parallel to the pin row that stands just proud of the circle (from the product photo).
POCKET_CLEAR = 0.3                  # pocket = board outline + 0.3 per side
POCKET_DEPTH = DISP["pcb_t"] + 0.2  # board recessed fully into the lid
GLASS_RECESS = 0.8                  # glass top below the lid top
LID_T = POCKET_DEPTH + DISP["glass_t"] + GLASS_RECESS                  # 4.6 mm
INNER_H = DISP_BACK_Y - 0.2 - FLOOR                                    # lid underside 0.2 below the board back
# Outline = glass circle + a rectangle (estimate from the photo: measure and adjust).
GLASS_TAB = dict(w=STRIP["len"], reach=GLASS_TAB_REACH, r=0.5)    # strip length along the pin row; flat edge this far past the rim; corner radius
GLASS_FIT = 0.5                     # opening = glass outline + 0.5 mm overall (0.25 per side)
CRADLE = dict(clear=0.4, wall=1.2, gap_half=DISP["tab_w"] / 2 + 0.5)           # ring around the round PCB
LIP_DEPTH = 2.0
PILOT = 1.7                  # M2 self-tapper pilots, blind, ending 0.6 below the lid top


def glass_outline(y, h, grow=0.0):
    """Glass outline prism (right-side coordinates): circle + flat-edged bump toward the pins."""
    R = GLASS_D / 2 + grow; t = GLASS_TAB
    hw = t["w"] / 2 + grow; z_edge = CZ - (GLASS_D / 2 + t["reach"] + grow)
    v = cq.Vector(0, 1, 0)
    body = cq.Solid.makeCylinder(R, h, cq.Vector(CX, y, CZ), v)
    tab = (cq.Workplane("XZ", origin=(0, y, 0)).center(CX, (z_edge + CZ - 10) / 2)
           .rect(2 * hw, (CZ - 10) - z_edge).extrude(-h).edges("|Y").fillet(t["r"] + grow).val())
    return body.fuse(tab).clean()


def build():
    top_w, _ = P.load_plates()
    total_h = FLOOR + INNER_H
    outer = S.rounded(S.footprint_prism(top_w, 0.0, total_h, S.EDGE_INSET), S.CORNER_R)
    cavity = S.rounded(S.footprint_prism(top_w, FLOOR, total_h, S.EDGE_INSET + WALL), max(0.5, S.CORNER_R - WALL))
    base = outer.cut(cavity)

    s = S.SCREW
    base = base.cut(cq.Solid.makeCylinder(s["hole"] / 2, 20, cq.Vector(s["x"], -5, s["z"]), cq.Vector(0, 1, 0)))
    base = base.cut(cq.Solid.makeCylinder(s["cbore_d"] / 2, 20, cq.Vector(s["x"], FLOOR - s["cbore_depth"], s["z"]),
                                          cq.Vector(0, 1, 0)))

    # slot beside the lidar tower: floor hole matching it + opening in the inboard wall; the motor
    # wires pass through to the lidar stack and the display leads drop down the same hole
    base = S.slot_openings(base)
    base = S.add_standoff_lips(base)          # cup both lidar standoffs: stops the box turning

    # lid with the round window and a short locating lip
    lid = S.rounded(S.footprint_prism(top_w, total_h, LID_T, S.EDGE_INSET), S.CORNER_R)
    lip_o = S.rounded(S.footprint_prism(top_w, total_h - LIP_DEPTH, LIP_DEPTH + 0.01, S.EDGE_INSET + WALL + S.LID_CLEARANCE),
                      max(0.5, S.CORNER_R - WALL))
    lip_i = S.footprint_prism(top_w, total_h - LIP_DEPTH - 1, LIP_DEPTH + 2, S.EDGE_INSET + WALL + S.LID_CLEARANCE + S.LID_LIP_T)
    lid = lid.fuse(lip_o.cut(lip_i))
    # pocket for the board (also clears the locating lip where the PCB reaches it)
    c = POCKET_CLEAR; b = DISP; v = cq.Vector(0, 1, 0)
    y_ceil = total_h + POCKET_DEPTH                            # = board front face
    pcb = cq.Solid.makeCylinder(b["d"] / 2 + c, y_ceil - (total_h - 10), cq.Vector(CX, total_h - 10, CZ), v)
    pcb = pcb.fuse(P.box(CX - b["tab_w"] / 2 - c, CX + b["tab_w"] / 2 + c, total_h - 10, y_ceil, TAB_EDGE_Z - c, CZ))
    lid = lid.cut(pcb)
    # glass presses up through a tear-drop opening
    # round glass presses up through a plain circular opening (no recess for the black strip)
    lid = lid.cut(cq.Solid.makeCylinder(GLASS_D / 2 + GLASS_FIT / 2, 20, cq.Vector(CX, total_h - 5, CZ), v))
    # screw pilots at the tab holes
    hz = TAB_EDGE_Z + b["hole_in"]
    for hx in (CX - b["hole_pitch"] / 2, CX + b["hole_pitch"] / 2):
        lid = lid.cut(cq.Solid.makeCylinder(PILOT / 2, total_h + LID_T - 0.6 - (y_ceil - 0.1), cq.Vector(hx, y_ceil - 0.1, hz), v))
    return base.clean(), lid.clean(), total_h


def display_solids(total_h):
    """Rough module for clearance checks (right-side coordinates)."""
    b = DISP
    board = cq.Solid.makeCylinder(b["d"] / 2, b["pcb_t"], cq.Vector(CX, DISP_BACK_Y, CZ), cq.Vector(0, 1, 0))
    board = board.fuse(P.box(CX - b["tab_w"] / 2, CX + b["tab_w"] / 2, DISP_BACK_Y, DISP_BACK_Y + b["pcb_t"], TAB_EDGE_Z, CZ))
    glass = glass_outline(DISP_BACK_Y + b["pcb_t"], b["glass_t"])
    pz = TAB_EDGE_Z + b["pin_row_in"]
    pw = b["hole_pitch"] / 2 - b["hole_d"] / 2 - 2.5          # plug edge 2.5 mm from the hole edge (measured)
    plugs = P.box(CX - pw, CX + pw, DISP_BACK_Y - 16.5, DISP_BACK_Y, pz - 1.3, pz + 1.3)
    return board.fuse(glass), plugs


def mirror(s):
    return s.mirror("YZ")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, lid, total_h = build()
    disp, plugs = display_solids(total_h)
    print("valid:", base.isValid(), lid.isValid())
    for name, s in (("display_box_base", base), ("display_box_lid", lid)):
        m = mirror(s)
        cq.exporters.export(m, str(OUT / f"{name}_in_place.step"))
        P.export_stl(S.to_print(m, flip=(name.endswith("lid"))), OUT / f"{name}.stl")
        bb = m.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {m.Volume() / 1000:.1f} cm³")
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape as D
    for n, a in (("display board+glass", disp), ("Dupont plugs", plugs)):
        for m, b in (("base", base), ("lid", lid)):
            d = D(a.wrapped, b.wrapped); d.Perform()
            print(f"  {n:20s} to {m}: {d.Value():.2f} mm")
    cq.exporters.export(mirror(disp.fuse(plugs)), str(OUT / "display_module_in_place.step"))
    print(f"display centre x {-CX:.1f}, z {CZ:.1f}; glass top y {DISP_BACK_Y + DISP['pcb_t'] + DISP['glass_t']:.1f}, "
          f"lid top y {total_h + LID_T:.1f}")


if __name__ == "__main__":
    # library for cad/right_box.py (BME280 + display in the right box); kept runnable for debugging
    print("note: the printable parts now come from cad/right_box.py")
    main()
