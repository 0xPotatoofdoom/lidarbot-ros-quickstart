"""ESP32-CAM case with IR TX + RX wings, for the pan-tilt camera head.

The camera head is a two-board stack (STEP): the ESP32-CAM in front (27 x 40 mm, x -13.0..14.1,
y 18.7..58.8, z 83.9..85.5, lens module at the top centre sticking out to z 92.2) and its programmer
board behind (z 71.3..72.9) on headers, resting on the tilt bracket's front frame (z 70.3..71.3). No
mounting holes, so the case slides down over the whole stack from above: front, sides and top are
covered; the back is the bracket and the bottom stays open (USB plug, SD card). Two catches at the
bottom of the side walls snap under the rear board's bottom edge; ribs on the inside of the front
rest on the ESP32-CAM's face. The front has a square window for the lens.

IR boards (21 x 24 mm, holes 15 mm apart, 3 mm in from the header edge) mount BEHIND side wings that
are part of the front plate, on M2.5 bosses on the wing's back face; the LED / receiver bends forward
over the board's top edge through a notch open at the wing's top, header and plugs hanging down. TX on
the right (+x), RX on the left. They point wherever the camera looks. The wings are WING_T thick (the
first print's 1.6 mm gave the screws nothing to hold) and the notch is open at the top (the first
print's closed window had to be cut away to fit the bent LED / receiver).
A fin on the top wall divides the LED from the receiver (it was a separate clip-on part first): it rises
above the sensors and reaches past their fronts, sloping back at 45 deg underneath, well out of the
camera's view.

Prints upright (as mounted), open bottom on the bed: the walls run down to one flat bottom, the wings'
undersides slope at 45 deg out from the side walls, the fin's front slopes at 45 deg, and the top wall
and the lens window's top are short bridges. No supports. (The first version printed front face down,
which the fin now rules out.)
STEP axes: x lateral, y up, z forward. Usage: .venv/bin/python cad/camera_ir_bracket.py
"""
from pathlib import Path

import cadquery as cq

import side_panels as P

OUT = Path(__file__).resolve().parent / "out"

STACK_X = (-13.4, 14.4)          # widest parts of the stack (headers / parts behind the ESP32-CAM) + 0.2
STACK_TOP = 58.8 + 0.2
BACK_Z = 71.5                    # case's back edge: 0.2 in front of the bracket frame
FRONT_IN = 87.7                  # inside of the front plate: clears the parts on the camera face (to z 87.4)
CAM_FACE = 85.5                  # ESP32-CAM front face (the ribs rest on it)
WALL = 1.6
BOTTOM = 17.2                    # side walls run below the boards for the catches
LENS = dict(cx=0.55, cy=52.75, w=9.9)                       # lens module 9.1 square + clearance
CATCH = dict(depth=1.0, y=(17.4, 18.5), z=(71.6, 72.8))     # under the rear board (bottom edge y 18.7)
RIB_X = ((-12.6, -10.8), (12.0, 13.8))                      # clear of the camera connector (x -7.3..8.9)

IRB = dict(l=24.0, w=21.0, t=1.6, hole_in=3.0, hole_pitch=15.0, standoff=1.5, boss_d=5.5, pilot=2.2)
BOARD_X_IN = 18.0                # board inner edge, each side (side wall outer face at 16.0)
BOARD_TOP = 60.5
SENSOR_WIN = dict(w=9.0, y0=-8.5)            # LED / receiver notch, open at the top; bottom from the board top
WING_T = 4.0                     # wing thickness, back from the front face

TILT_AXIS = (38.3, 52.5)         # (y, z): tilt servo horns at x +-23 in the STEP
PAN_AXIS = (1.25, 35.65)         # (x, z): centre of the pan horn plate (approximate)

FIN = dict(t=2.0, top_above_board=9.5, front=97.5, slope_from=58.3)   # divider fin (x centred); slope starts
                                 # on the front face above the lens window (top 57.7)
FRONT_OUT = FRONT_IN + WALL
WING_BACK = FRONT_OUT - WING_T    # wings' back face (boards' bosses start here)


def build():
    xl, xr = STACK_X
    # shell: front plate + side walls + top wall, open at the back and bottom
    case = P.box(xl - WALL, xr + WALL, BOTTOM, STACK_TOP + WALL, BACK_Z, FRONT_OUT)
    case = case.cut(P.box(xl, xr, BOTTOM - 1, STACK_TOP, BACK_Z - 1, FRONT_IN))
    # lens window
    L = LENS
    case = case.cut(P.box(L["cx"] - L["w"] / 2, L["cx"] + L["w"] / 2, L["cy"] - L["w"] / 2, L["cy"] + L["w"] / 2,
                          FRONT_IN - 1, FRONT_OUT + 1))
    # ribs from the front plate back onto the camera face
    for rx0, rx1 in RIB_X:
        case = case.fuse(P.box(rx0, rx1, 20.0, 36.0, CAM_FACE + 0.05, FRONT_IN + 0.01))   # below the header pin tips (y >= 38.6)
    # catches under the rear board's bottom edge
    c = CATCH
    for sx, xw in ((-1, xl), (1, xr)):
        case = case.fuse(P.box(*sorted((xw, xw - sx * c["depth"])), c["y"][0], c["y"][1], c["z"][0], c["z"][1]))

    # wings (part of the front plate) and the IR boards behind them
    boards = {}
    for name, sx in (("tx", 1), ("rx", -1)):
        bx = sorted((sx * BOARD_X_IN, sx * (BOARD_X_IN + IRB["w"])))
        cx = sum(bx) / 2
        by0 = BOARD_TOP - IRB["l"]
        # wing: from the side wall out past the board, underside rising at 45 deg from the case bottom
        xw, xo = sx * (xr if sx > 0 else -xl), sx * (BOARD_X_IN + IRB["w"] + 1.5)
        hy0 = by0 + IRB["hole_in"]
        y_at_wall = hy0 - IRB["boss_d"] / 2 - 1.0 - (BOARD_X_IN + IRB["w"] / 2 + IRB["hole_pitch"] / 2 - abs(xw))
        prof = [(xw, BOTTOM), (xw, BOARD_TOP + 1.5), (xo, BOARD_TOP + 1.5),
                (xo, y_at_wall + abs(xo - xw)), (xw + sx * max(0.0, BOTTOM - y_at_wall), BOTTOM)]
        wing = cq.Workplane("XY").polyline(prof).close().extrude(WING_T).translate((0, 0, WING_BACK)).val()
        case = case.fuse(wing)
        w = SENSOR_WIN
        case = case.cut(P.box(cx - w["w"] / 2, cx + w["w"] / 2, BOARD_TOP + w["y0"], BOARD_TOP + 5,
                              WING_BACK - 1, FRONT_OUT + 1))
        hy = by0 + IRB["hole_in"]
        for hx in (cx - IRB["hole_pitch"] / 2, cx + IRB["hole_pitch"] / 2):
            case = case.fuse(cq.Solid.makeCylinder(IRB["boss_d"] / 2, IRB["standoff"] + 0.01,
                                                   cq.Vector(hx, hy, WING_BACK - IRB["standoff"]), cq.Vector(0, 0, 1)))
            case = case.cut(cq.Solid.makeCylinder(IRB["pilot"] / 2, IRB["standoff"] + WING_T - 0.6,
                                                  cq.Vector(hx, hy, WING_BACK - IRB["standoff"] - 0.01), cq.Vector(0, 0, 1)))
        for rxx in (bx[0] + 2, bx[1] - 2):                       # rests near the sensor end
            case = case.fuse(cq.Solid.makeCylinder(1.2, IRB["standoff"] + 0.01,
                                                   cq.Vector(rxx, BOARD_TOP - 11, WING_BACK - IRB["standoff"]), cq.Vector(0, 0, 1)))
        zf = WING_BACK - IRB["standoff"]                         # board front face
        board = P.box(bx[0], bx[1], by0, BOARD_TOP, zf - IRB["t"], zf)
        sensor = P.box(cx - 3, cx + 3, BOARD_TOP - 7, BOARD_TOP + 6, zf, zf + 9)    # bent forward through the notch (photo)
        plug = P.box(cx - 4.5, cx + 4.5, by0 - 16, by0, zf - IRB["t"] - 1.0, zf + 1.0)
        boards[name] = board.fuse(sensor).fuse(plug)
    # divider fin between the LED and the receiver, along the top and out past the front
    top = STACK_TOP + WALL
    fin_top = BOARD_TOP + FIN["top_above_board"]
    f0, f1, ys = FRONT_OUT, FIN["front"], FIN["slope_from"]
    prof = [(BACK_Z, top - 0.01), (f0 - 0.01, top - 0.01), (f0 - 0.01, ys), (f0, ys), (f1, ys + (f1 - f0)),
            (f1, fin_top), (BACK_Z, fin_top)]
    fin = (cq.Workplane("YZ").polyline([(y, z) for z, y in prof]).close()
           .extrude(FIN["t"]).translate((-FIN["t"] / 2, 0, 0)))
    case = case.fuse(fin.val())
    return case.clean(), boards


def moved(s, tilt, pan):
    s = s.rotate(cq.Vector(0, TILT_AXIS[0], TILT_AXIS[1]), cq.Vector(1, TILT_AXIS[0], TILT_AXIS[1]), tilt)
    return s.rotate(cq.Vector(PAN_AXIS[0], 0, PAN_AXIS[1]), cq.Vector(PAN_AXIS[0], 1, PAN_AXIS[1]), pan)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    b, boards = build()
    print("valid:", b.isValid())
    cq.exporters.export(b, str(OUT / "camera_ir_case_in_place.step"))
    printable = b.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90)           # upright: STEP y up, bottom on the bed
    bb = printable.BoundingBox()
    P.export_stl(printable.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin)), OUT / "camera_ir_case.stl")
    bb = b.BoundingBox()
    print(f"camera_ir_case: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {b.Volume() / 1000:.1f} cm³ "
          f"(~{b.Volume() / 1000 * 1.27:.0f} g PETG)")
    return b, boards


if __name__ == "__main__":
    main()
