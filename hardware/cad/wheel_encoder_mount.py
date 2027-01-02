"""Wheel encoder mounts: MT6701 boards ("V1352", 23 x 23 mm) reading a magnet on each wheel hub.

For each wheel:
  - an L bracket held by the two outer motor-bracket screws on the top plate (x +-49.5,
    z 43 / 73 — replace with screws ~2 mm longer). It bridges over the tyre and drops down
    outside the wheel, holding the MT6701 chip-side-in, centred on the axle;
  - a magnet carrier that fits over the hub screw head and brings the diametric disc magnet to
    within ~1.5 mm of the chip (the hub screw is recessed 7 mm inside the rim face).
Geometry from Yahboom's STEP: axle at y -36, z 58; rim face x +-99.2; hub screw head top x +-92.3;
tyre top y -1. STEP axes: x lateral, y up, z forward. Right side is modelled; left is a mirror.
Usage: .venv/bin/python cad/wheel_encoder_mount.py
"""
from pathlib import Path

import cadquery as cq

import side_panels as P

OUT = Path(__file__).resolve().parent / "out"

AXLE_Y, AXLE_Z = -36.0, 58.0
RIM_FACE_X = 99.2
HUB_SCREW_TOP_X = 92.3
HUB_SCREW_D = 10.0            # head is ~9 x 10 mm in the STEP
SCREWS = [(49.5, 43.0), (49.5, 73.0)]   # outer motor-bracket screws on the top plate

# MT6701 board: chip centred; 4 holes ~2.3 mm on a 17.2 mm square
BOARD = dict(size=23.0, t=1.6, hole_pitch=17.2, chip_h=1.6)   # chip_h: tallest part on the chip side
RIM_CLEAR = 1.0               # chip-side parts to the rim face
BOSS_H = 2.5                  # board back to the drop plate (clears header solder joints)
BOSS_D = 5.0
PILOT = 1.7                   # M2 self-tapping
PLATE_T = 3.0

PAD_T = 4.0                   # base pad on the top plate (top face y 0)
ARM_Y = (3.0, 9.0)            # arm over the tyre: 4 mm above the tyre top (y -1)
WIDTH_Z = (36.0, 80.0)        # constant section along z -> prints on its side without supports
PAD_X = (42.0, 71.0)
CBORE = dict(hole=3.4, d=6.6, depth=2.0)
DROP_BOTTOM_Y = AXLE_Y - BOARD["size"] / 2 - 2.0

MAGNET = dict(d=6.0, t=2.5)   # disc magnet supplied with the board (measure and adjust)
AIR_GAPS = (1.0, 1.5, 2.0)    # magnet face to chip face
CARRIER_D = 12.0
SOCKET = dict(d=HUB_SCREW_D + 0.4, depth=2.0)


def bracket():
    chip_face_x = RIM_FACE_X + RIM_CLEAR + BOARD["chip_h"]          # board's chip-side face
    board_back_x = chip_face_x + BOARD["t"]
    plate_x0 = board_back_x + BOSS_H
    plate_x1 = plate_x0 + PLATE_T
    z0, z1 = WIDTH_Z

    pad = P.box(PAD_X[0], PAD_X[1], 0.0, PAD_T, z0, z1)
    arm = P.box(PAD_X[1] - 6, plate_x1, ARM_Y[0], ARM_Y[1], z0, z1)
    riser = P.box(PAD_X[1] - 6, PAD_X[1], 0.0, ARM_Y[1], z0, z1)          # joins pad to the raised arm
    drop = P.box(plate_x0, plate_x1, DROP_BOTTOM_Y, ARM_Y[1], z0, z1)
    gusset = (cq.Workplane("XY").polyline([(plate_x0, ARM_Y[0]), (plate_x0 - 5, ARM_Y[0]), (plate_x0, ARM_Y[0] - 5)])
              .close().extrude(z1 - z0).translate((0, 0, z0))).val()
    b = pad.fuse(arm).fuse(riser).fuse(drop).fuse(gusset)

    for sx, sz in SCREWS:
        b = b.cut(cq.Solid.makeCylinder(CBORE["hole"] / 2, 20, cq.Vector(sx, -5, sz), cq.Vector(0, 1, 0)))
        b = b.cut(cq.Solid.makeCylinder(CBORE["d"] / 2, 20, cq.Vector(sx, PAD_T - CBORE["depth"], sz), cq.Vector(0, 1, 0)))

    half = BOARD["hole_pitch"] / 2
    for dy in (-half, half):
        for dz in (-half, half):
            y, z = AXLE_Y + dy, AXLE_Z + dz
            boss = cq.Solid.makeCylinder(BOSS_D / 2, BOSS_H + 0.01, cq.Vector(board_back_x, y, z), cq.Vector(1, 0, 0))
            pilot = cq.Solid.makeCylinder(PILOT / 2, BOSS_H + PLATE_T - 0.6, cq.Vector(board_back_x - 0.1, y, z),
                                          cq.Vector(1, 0, 0))
            b = b.fuse(boss).cut(pilot)
    # wire slot for the 5-pin header (J1) — orient the board with J1 at the top
    b = b.cut(P.box(plate_x0 - 0.1, plate_x1 + 0.1, AXLE_Y + half - 1, AXLE_Y + half + 5, AXLE_Z - 7, AXLE_Z + 7))
    return b.clean(), chip_face_x - BOARD["chip_h"], (plate_x0, plate_x1)


def carrier(chip_x, gap):
    """Cup over the hub screw head with a magnet pocket on top (right wheel, axis along x)."""
    base_x = HUB_SCREW_TOP_X - SOCKET["depth"]
    top_x = chip_x - gap                      # magnet face flush with the carrier top
    h = top_x - base_x
    c = cq.Solid.makeCylinder(CARRIER_D / 2, h, cq.Vector(base_x, AXLE_Y, AXLE_Z), cq.Vector(1, 0, 0))
    c = c.cut(cq.Solid.makeCylinder(SOCKET["d"] / 2, SOCKET["depth"], cq.Vector(base_x, AXLE_Y, AXLE_Z), cq.Vector(1, 0, 0)))
    c = c.cut(cq.Solid.makeCylinder(MAGNET["d"] / 2 + 0.15, MAGNET["t"] + 0.1,
                                    cq.Vector(top_x - MAGNET["t"] - 0.1, AXLE_Y, AXLE_Z), cq.Vector(1, 0, 0)))
    return c, h


def mirror_x(s):
    return s.mirror("YZ")


def to_print_on_side(s):
    """Lay the bracket's constant section on the bed (STEP z -> print Z)."""
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def to_print_upright(s):
    """Carrier: axis vertical, socket down."""
    s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -90)   # +x -> +z
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    br, chip_x, (px0, px1) = bracket()
    cq.exporters.export(br, str(OUT / "encoder_bracket_right_in_place.step"))
    cq.exporters.export(mirror_x(br), str(OUT / "encoder_bracket_left_in_place.step"))
    P.export_stl(to_print_on_side(br), OUT / "encoder_bracket_right.stl")
    P.export_stl(to_print_on_side(mirror_x(br)), OUT / "encoder_bracket_left.stl")
    bb = br.BoundingBox()
    print(f"bracket: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, outer face at x ±{px1:.1f} "
          f"(wheels at ±{RIM_FACE_X}); chip at x ±{chip_x:.1f}")
    for gap in AIR_GAPS:
        c, h = carrier(chip_x, gap)
        if gap == 1.5:
            cq.exporters.export(c, str(OUT / "magnet_carrier_in_place.step"))
        P.export_stl(to_print_upright(c), OUT / f"magnet_carrier_gap{gap:.1f}.stl")
        print(f"magnet carrier gap {gap} mm: height {h:.1f} mm, magnet face at x ±{chip_x - gap:.1f}")


if __name__ == "__main__":
    main()
