"""Right sensor box: BME280 on the floor + GC9A01 round display hanging from the lid.

Top plate rear corner on the rover's RIGHT (seen from behind). Note: in the STEP's axes +x is the
rover's LEFT, so the box is designed on the +x side (sensor_box.py / display_box.py coordinates) and
mirrored to -x here. Base = the BME280 box (sensor_box.py: slot hole + inboard wall opening
for the motor wires, lips on both lidar standoffs, hold-down on the rear-right standoff screw, vents,
BME280 on two M2 posts with its pins over the slot), made taller for the display. Lid = the display
lid (display_box.py: round window, two M2 posts at the display's tab holes, ring centring the glass).
The display sits ~10 mm above the BME280; its plugs hang at the back of the box, clear of the BME280.
Usage: .venv/bin/python cad/right_box.py -> cad/out/right_box_base.stl, right_box_lid.stl
"""
from pathlib import Path

import cadquery as cq

import side_panels as P
import sensor_box as S
import display_box as Dm

OUT = Path(__file__).resolve().parent / "out"


def build():
    S.INNER_H = Dm.INNER_H                       # same floor (3 mm); walls tall enough for the display
    base, _, info = S.build()
    _, lid, total_h = Dm.build()
    return base, lid, total_h, info


def mirror(s):
    return s.mirror("YZ")                        # +x (rover's left) -> -x (rover's right)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, lid, total_h, (hx, hz, half, bx0) = build()
    disp, plugs = Dm.display_solids(total_h)
    base_m, lid_m = mirror(base), mirror(lid)
    bme = P.box(bx0, bx0 + S.BME["w"], S.FLOOR + S.POST_H, S.FLOOR + S.POST_H + 1.6 + 2.0,
                hz - S.BME["l"] / 2, hz + S.BME["l"] / 2)              # board + parts on it
    print("valid:", base.isValid(), lid.isValid())
    for name, s, flip in (("right_box_base", base_m, False), ("right_box_lid", lid_m, True)):
        cq.exporters.export(s, str(OUT / f"{name}_in_place.step"))
        P.export_stl(S.to_print(s, flip), OUT / f"{name}.stl")
        bb = s.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {s.Volume() / 1000:.1f} cm³")
    cq.exporters.export(mirror(disp.fuse(plugs).fuse(bme)), str(OUT / "right_box_contents_in_place.step"))
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape as D
    for n, a in (("display", disp), ("display plugs", plugs), ("BME280", bme)):
        for m, b in (("base", base), ("lid", lid)):
            d = D(a.wrapped, b.wrapped); d.Perform()
            print(f"  {n:14s} to {m}: {d.Value():.2f} mm")
    for n, a in (("display", disp), ("display plugs", plugs)):
        d = D(a.wrapped, bme.wrapped); d.Perform()
        print(f"  {n:14s} to BME280: {d.Value():.2f} mm")


if __name__ == "__main__":
    main()
