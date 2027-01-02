"""Snap-in side panels that close the 45 mm gap between the MicroROS V2's two main plates.

Two pieces, both following the exact plate outline from Yahboom's STEP:
  - rear:  U-shaped wall from behind the left wheel, round the back, to behind the right wheel
  - front: panel across the nose, between the wheel notches
Each snaps onto the existing plate standoffs with C-clips, so no drilling.
The sides beside the wheels stay open (motor shafts and tyres pass through there).

STEP axes: x lateral, y up, z forward. Exports are rotated for printing (footprint on the bed).
Usage: .venv/bin/python cad/side_panels.py   -> cad/out/*.stl, *.step and a preview PNG
"""
import math
from pathlib import Path

import cadquery as cq
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL, TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Plane
from OCP.BRepTools import BRepTools
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

ROOT = Path(__file__).resolve().parent.parent
STEP = ROOT / "cad/yahboom/microros_v2_ptz.step"
OUT = ROOT / "cad/out"

# --- Parameters (mm) -------------------------------------------------------------------
GAP_BOTTOM_Y = -47.0      # top face of the bottom plate
GAP_TOP_Y = -2.0          # underside of the top plate
HEIGHT_CLEARANCE = 0.4    # total; panel = 44.6 mm tall in a 45.0 mm gap
EDGE_INSET = 0.5          # panel's outer face sits this far inside the plate edge
WALL = 2.4                # wall thickness (6 lines at 0.4 mm)
REAR_WALL = 4.0           # rear panel: 10 lines. The 2.4 mm print snapped into three when pried off

REAR_END_Z = 16.0         # rear wall ends here on each side (tyres start at z ~22 at axle height)
FRONT_START_Z = 80.0      # front panel covers the outline ahead of this...
FRONT_HALF_WIDTH = 64.0   # ...and within this lateral half-width (stays clear of the tyres)

# M3 hex standoffs joining the plates (centres, from the STEP); ~5.4 mm across corners
REAR_STANDOFFS = [(-60.0, -43.0), (60.0, -43.0)]
FRONT_STANDOFFS = [(-31.5, 82.0), (31.5, 82.0)]
CASTER_NOTCH_FILL_X = (-25.0, 25.0)   # bottom-plate notch round the caster mount (STEP)
CASTER_NOTCH_FILL_Z = (-90.0, -44.0)
MOTOR_BRACKET_FRONT_Z = 78.0   # front face of the motor brackets (STEP)
STANDOFF_D = 5.6          # clip bore (hex is 5.0 across flats / 5.4 across corners)
CLIP_WALL = 1.8
CLIP_OPENING = 4.4        # snap opening (narrower than the 5.0 mm across flats)
CLIP_H = None            # None = full panel height (a short top clip would print as an unsupported ledge)

VENT_SLOTS = 5            # horizontal vent slots in both straight side walls behind the wheels
VENT_W, VENT_H, VENT_PITCH = 26.0, 3.0, 6.0
VENT_CENTER_Z = -6.0      # side walls run straight at x = +-85 between z ~ -15 and +10
CABLE_NOTCH = None          # (was a 22 x 10 mm notch in the rear wall's bottom edge; removed)
TOP_CABLE_NOTCH = dict(x=-42.0, r=6.0)                   # half-moon in the rear wall's top edge (rover's right)
# Pi Zero 2W (65 x 30, M2.5 holes on 58 x 23) on a shelf moulded onto the bottom of the rear wall,
# left of the caster block, running forward under the battery; header on the outboard edge (x ~ -46.5)
# so Dupont plugs stand up beside the battery; SD card end at the rear wall. Prints flat with the panel.
PI_SHELF = dict(x=(-50.0, -20.0), z=(-72.5, -7.5), t=2.0, margin=1.5, hole_in=3.5,   # z: 2 mm forward for the 4 mm rear wall
                reach_x=-56.8,          # shelf widened outboard to join the rear snap clip at (-60, -43),
                                        # stopping 0.5 mm short of the standoff's slide-in path (x > -57.3)
                boss_d=5.5, boss_h=2.5, pilot=2.2)          # M2.5 x 6 self-tappers
# Battery pack's charge lead (female DC barrel socket on a pigtail) held in the rear wall, socket face
# flush with the outside so a charger plugs straight in without the dock. Low on the rover's left
# (+x), opposite the Pi, clear of the DS18B20 holder (x <= 31.5). The cradle stands on the panel's
# bottom edge and a 2 mm web runs from it to the base of the rear-left snap clip at (60, -43),
# stopping 0.5 mm short of the standoff's slide-in path, mirroring the Pi shelf on the other side.
# Hole fits sockets up to ~10.5 mm across; the body lies in a U-cradle cinched with a zip tie
# through the slot under it.
CHARGE_JACK = dict(cx=41.0, hole_d=12.0, cradle_w=15.0, cradle_l=14.0, floor=1.2,
                   tie_w=4.0, tie_h=2.0, tie_gap=0.8, tie_at=8.0, web_t=2.0, reach_x=56.8)
# Zip-tie pull points (the panel had nothing to grab and snapped when pushed off from the ends): at
# each rear snap clip, a horizontal slot through the exterior wall on each side of the web that runs
# out to the snap column, plus a horizontal slot through that web. A zip tie goes in through one
# exterior slot, through the web, and back out the other: the loop hangs outside, and pulling it
# straight back loads only the web and the snap clip.
FINGER_PULLS = None
ZIP_PULLS = dict(x=60.0, web_t=4.0, yc=-24.0, slot_t=2.2, slot_h=5.0, side_gap=0.1, web_z=-57.0)
# Orange Pi Wi-Fi antenna: Ø5 x 63 mm rod, cable out of one end to the Pi's IPEX plug. Lies fore-aft
# on the Pi shelf along the Pi's inboard long edge, in the gap between the Pi (x -20) and the caster
# block (x -11.5), in three U-clips that open upward: press the rod straight down into them. The
# shelf is widened inboard to carry them. (The outboard edge is blocked by the rear snap column.)
ANTENNA = dict(d=5.0, L=63.0, cx=-15.75, clips_z=(-64.0, -40.0, -16.0), clip_len=6.0, clear=0.1,
               clip_wall=1.2, opening=4.3, shelf_x1=-12.0)
DISPLAY_WIRE_NOTCH = None   # display wires now go through the top-plate slot (was: notch in the left wall's top edge)

# DS18B20 pluggable terminal board (20 x 23 x 1.6) on the rear wall's inner face, turned so
# the 23 mm edge is horizontal: header points +x, probe wires leave -x toward the battery.
# Sits right of the rear-centre standoff (x 0, z -76.5). Top and bottom grooved rails; slide
# the board in from -x (before fitting the panel) until it hits the stops at +x.
TERM_HOLDER = dict(cx=17.0, length=23.0, height=20.0, t=1.6, clear=0.3, grip=1.5,
                   back_gap=3.0, rail_t=3.0, front_lip=1.6, stop=1.5)

# IR TX (Dorhea HX-53) + RX (HX-M121): 21 x 24 mm boards; LED / receiver lens on one 21 mm edge
# (centred, facing out parallel to the board), header on the opposite edge, two 3 mm holes
# 15 mm apart along the header edge, ~3 mm in from the edges. The boards bolt back to back
# through a centre divider (TX right, RX left, components facing out), emitting edge against the
# front panel. Raised clear of the blocks between the motors (y -36..-22) so the Dupont plugs
# on the headers clear them.
# IR TX + RX boards (21 x 24 mm, two holes 15 mm apart, 3 mm in from the header edge) lie flat
# against the inside of the nose, component side forward, LED / receiver bent forward through holes
# at the board's outer end; headers point sideways to the middle so the leads run down the centre.
# Stacked: TX on top (header pointing -x), RX below (header pointing +x), so the two plugs sit at
# different heights in the middle. A flat pad per board takes out the nose's curve.
IR_ON_FRONT_PANEL = False   # IR moved to the camera head (cad/camera_ir_bracket.py); nose is plain
IR_FRONT = dict(board=dict(l=24.0, w=21.0, t=1.6, hole_in=3.0, hole_pitch=15.0),
                boards={"tx": dict(header_x=2.0, dir=1, level="top"),      # board spans x 2..26
                        "rx": dict(header_x=-2.0, dir=-1, level="bottom")}, # board spans x -26..-2
                edge_gap=0.9,                        # board edge to panel top / bottom
                pad_min=1.5,                         # pad thickness at its thinnest (outer) edge
                standoff=1.5,                        # bosses keep the SMD parts off the pad
                boss_d=5.5, pilot=2.2,               # M2.5 x 6 self-tappers
                sensor_from_end=4.5,                 # LED / receiver centre in from the board's outer end
                tx_hole=dict(w=9.0, h=5.8), rx_hole=dict(w=10.0, h=7.5))   # long slots: bend position is a guess


# --- Plate outlines from the STEP --------------------------------------------------------
def plate_outer_wire(shell):
    best = None
    e = TopExp_Explorer(shell, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Plane and abs(s.Plane().Axis().Direction().Y()) > 0.99:
            g = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, g)
            if best is None or g.Mass() > best[1]:
                best = (f, g.Mass())
        e.Next()
    return cq.Wire(BRepTools.OuterWire_s(best[0]))


def load_plates():
    r = STEPControl_Reader()
    r.ReadFile(str(STEP))
    r.TransferRoots()
    shells = []
    e = TopExp_Explorer(r.OneShape(), TopAbs_SHELL)
    while e.More():
        shells.append(e.Current())
        e.Next()
    return plate_outer_wire(shells[11]), plate_outer_wire(shells[821])


def prism_from_wire(wire, y0, h):
    """Extrude a horizontal wire (any y) into a solid spanning y0..y0+h."""
    face = cq.Face.makeFromWires(wire)
    solid = cq.Solid.extrudeLinear(face, cq.Vector(0, 1, 0))
    solid = solid.translate(cq.Vector(0, -face.Center().y - 0.5, 0))   # make it straddle
    big = cq.Solid.extrudeLinear(face, cq.Vector(0, 400, 0)).translate(cq.Vector(0, -200 - face.Center().y, 0))
    slab = cq.Solid.makeBox(400, h, 400, pnt=cq.Vector(-200, y0, -200))
    return big.intersect(slab)


def footprint(top_wire, bottom_wire, y0, h):
    """Region inside both plate outlines, as a prism y0..y0+h.

    Exception: the bottom plate's rear notch round the caster mount is ignored (the top plate
    has none), so the wall runs straight across the back instead of wrapping into the notch —
    the caster mount pokes 5 mm above the bottom plate and would block the panel sliding in.
    """
    bottom = prism_from_wire(bottom_wire, y0, h).fuse(box(*CASTER_NOTCH_FILL_X, y0, y0 + h, *CASTER_NOTCH_FILL_Z))
    return prism_from_wire(top_wire, y0, h).intersect(bottom)


def offset_prism(top_wire, bottom_wire, y0, h, inset):
    tw = top_wire.offset2D(-inset)[0]
    bw = bottom_wire.offset2D(-inset)[0]
    return footprint(tw, bw, y0, h)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, pnt=cq.Vector(x0, y0, z0))


def clip(cx, cz, y0, y1, open_dir):
    """C-clip round a vertical standoff, opening facing open_dir (unit (dx, dz))."""
    h = y1 - y0
    # "XZ" workplane: local x -> world x, local y -> world z, normal -y (extrude(-h) goes +y)
    ring = (cq.Workplane("XZ").center(cx, cz).circle(STANDOFF_D / 2 + CLIP_WALL)
            .circle(STANDOFF_D / 2).extrude(-h).translate((0, y0, 0)))
    dx, dz = open_dir
    # slot from the centre out through the ring on the open side
    L = STANDOFF_D + 2 * CLIP_WALL
    ang = math.degrees(math.atan2(dx, dz))
    slot = (cq.Workplane("XY").box(CLIP_OPENING, h + 2, L, centered=(True, False, False))
            .rotate((0, 0, 0), (0, 1, 0), ang).translate((cx, y0 - 1, cz)))
    return ring.cut(slot).val()


def clip_with_arm(cx, cz, wall_solid, y0, y1, inward=None):
    """Clip opening toward `inward` (default: the chassis centre), with an arm out to the wall."""
    if inward is None:
        n = math.hypot(cx, cz - 5)
        inward = (-cx / n, -(cz - 5) / n)
    c = clip(cx, cz, y0, y1, inward)
    # arm: a bar from the clip outward (away from centre) far enough to bury in the wall
    outward = (-inward[0], -inward[1])
    ang = math.degrees(math.atan2(outward[0], outward[1]))
    arm = (cq.Workplane("XY").box(4.0, y1 - y0, 30.0, centered=(True, False, False))
           .translate((0, 0, STANDOFF_D / 2 + 0.5))
           .rotate((0, 0, 0), (0, 1, 0), ang).translate((cx, y0, cz))).val()
    return c.fuse(arm)


def wedge_under(x0, x1, y_top, z_front, z_back=-90.0):
    """45° support wedge below a ledge whose underside is at y_top, front edge at z_front.

    Thickest at the back (the wall), zero at z_front, so the ledge prints without supports
    in the footprint-down orientation. Anything beyond the panel is clipped by the caller.
    """
    d = z_front - z_back
    pts = [(y_top, z_front), (y_top, z_back), (y_top - d, z_back)]
    return (cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)).val()


def add_charge_jack(rear, envelope, y0, h):
    j = CHARGE_JACK; r = j["hole_d"] / 2
    yb = y0 + j["floor"] + j["tie_h"] + j["tie_gap"]          # bottom of the bore
    cy = yb + r
    x0, x1 = j["cx"] - j["cradle_w"] / 2, j["cx"] + j["cradle_w"] / 2
    wall_in = rear.intersect(box(x0, x1, cy - 1, cy + 1, -100, -60)).BoundingBox().zmax
    zf = wall_in + j["cradle_l"]
    cradle = box(x0, x1, y0, cy + 1.0, -100.0, zf)              # stands on the bed; walls end 1 mm above the axis
    web = box(x0, j["reach_x"], y0, y0 + j["web_t"], -100.0, zf)  # ties it into the rear-left clip
    rear = rear.fuse(cradle.fuse(web).intersect(envelope))
    rear = rear.cut(cq.Solid.makeCylinder(r, 60, cq.Vector(j["cx"], cy, -110), cq.Vector(0, 0, 1)))  # hole + bore
    rear = rear.cut(box(j["cx"] - r, j["cx"] + r, cy, cy + 10, wall_in - 0.5, zf + 1))               # open top
    tz = wall_in + j["tie_at"]
    rear = rear.cut(box(x0 - 1, x1 + 1, yb - j["tie_gap"] - j["tie_h"], yb - j["tie_gap"],
                        tz - j["tie_w"] / 2, tz + j["tie_w"] / 2))  # zip-tie tunnel under the bore
    return rear


def add_finger_pulls(rear, top_w, bot_w, y0, h, stage):
    """stage 'pads': hidden inner pads (before the holders); stage 'cuts': the pulls (after them)."""
    m = FINGER_PULLS
    sh = lambda a, b: offset_prism(top_w, bot_w, y0 - 1, h + 2, EDGE_INSET + a).cut(
        offset_prism(top_w, bot_w, y0 - 1, h + 2, EDGE_INSET + b))
    outside = offset_prism(top_w, bot_w, y0 - 1, h + 2, EDGE_INSET)
    outside = box(-200, 200, y0 - 1, y0 + h + 1, -200, 200).cut(outside)       # air beyond the outer face
    y1o = m["cy"] + m["h"] / 2
    for sx in (1, -1):
        cx = sx * m["cx"]
        # inner pad first, trimmed to the buried envelope like the other fused features
        pad = sh(REAR_WALL - 0.5, REAR_WALL + m["pad"]).intersect(
            box(cx - m["w"] / 2 - 3, cx + m["w"] / 2 + 3, m["cy"] - m["h"] / 2 - 3, y1o + m["undercut"] + 3, -200, -40))
        if stage == "pads":
            rear = rear.fuse(pad)
            continue
        slot = (cq.Workplane("XY", origin=(0, 0, -200)).center(cx, m["cy"]).slot2D(m["w"], m["h"]).extrude(160).val())
        rear = rear.cut(slot.intersect(sh(-1.0, m["depth"]).fuse(outside)).intersect(box(-200, 200, -100, 100, -200, -40)))
        under = box(cx - m["w"] / 2 + m["h"] / 2, cx + m["w"] / 2 - m["h"] / 2, m["cy"], y1o + m["undercut"], -200, -40)
        rear = rear.cut(under.intersect(sh(m["lip"], m["depth"])))
    return rear


def antenna_cy(y0):
    a = ANTENNA
    return y0 + PI_SHELF["t"] + a["d"] / 2 + a["clear"] + a["clip_wall"]       # clip floor sits on the shelf


def add_antenna_clip(rear, envelope, y0):
    a = ANTENNA; ri = a["d"] / 2 + a["clear"]; ro = ri + a["clip_wall"]; cy = antenna_cy(y0)
    m = PI_SHELF; z0, z1 = m["z"]; g = m["margin"]
    # widen the shelf inboard under the clips
    rear = rear.fuse(box(m["x"][1], a["shelf_x1"], y0, y0 + m["t"], -120, z1 + g).intersect(envelope))
    for zc in a["clips_z"]:
        zs = zc - a["clip_len"] / 2
        ring = cq.Solid.makeCylinder(ro, a["clip_len"], cq.Vector(a["cx"], cy, zs), cq.Vector(0, 0, 1))
        base = box(a["cx"] - ro, a["cx"] + ro, y0 + m["t"] - 0.01, cy, zs, zs + a["clip_len"])   # solid under the ring
        clip = ring.fuse(base)
        clip = clip.cut(cq.Solid.makeCylinder(ri, a["clip_len"] + 2, cq.Vector(a["cx"], cy, zs - 1), cq.Vector(0, 0, 1)))
        clip = clip.cut(box(a["cx"] - a["opening"] / 2, a["cx"] + a["opening"] / 2, cy, cy + ro + 1, zs - 1, zs + a["clip_len"] + 1))
        rear = rear.fuse(clip)
    return rear


def antenna_solid(y0):
    a = ANTENNA; zc = sum(a["clips_z"]) / len(a["clips_z"])
    return cq.Solid.makeCylinder(a["d"] / 2, a["L"], cq.Vector(a["cx"], antenna_cy(y0), zc - a["L"] / 2), cq.Vector(0, 0, 1))


def add_zip_pulls(rear, y0, y1):
    m = ZIP_PULLS; t2 = m["slot_t"] / 2; ya, yb = m["yc"] - m["slot_h"] / 2, m["yc"] + m["slot_h"] / 2
    for sx in (1, -1):
        cx = sx * m["x"]
        # slot through the web (along x), between the snap column and the wall
        rear = rear.cut(box(cx - m["web_t"] / 2 - 1, cx + m["web_t"] / 2 + 1, ya, yb, m["web_z"] - t2, m["web_z"] + t2))
        # slots through the exterior wall (along z), one each side of the web
        for side in (-1, 1):
            xh = cx + side * (m["web_t"] / 2 + m["side_gap"] + t2)
            rear = rear.cut(box(xh - t2, xh + t2, ya, yb, -110, m["web_z"] + t2))   # runs on to meet the web slot
    return rear


def add_term_holder(rear, envelope, y0, h):
    t = TERM_HOLDER
    x0, x1 = t["cx"] - t["length"] / 2, t["cx"] + t["length"] / 2
    xs1 = x1 + t["stop"]
    # inner face of the rear wall across the board's span (most forward point; the wall curves)
    wall_front = rear.intersect(box(x0 - 1, x1 + 1, y0, y0 + h, -100, -60)).BoundingBox().zmax
    zb = wall_front + t["back_gap"]                  # board's back face
    gz0, gz1 = zb - t["clear"], zb + t["t"] + t["clear"]
    # board edges: top rail sits flush with the panel top, which keeps the bottom rail's
    # support wedge clear of the caster mount (top at y -42, x within +-11.5)
    yb1 = y0 + h - (t["rail_t"] + t["clear"])
    yb0 = yb1 - t["height"]
    rail_z1 = gz1 + t["front_lip"]
    for edge, outward in ((yb0, -1), (yb1, 1)):
        # rail body: from inside the wall to the front lip, spanning past the board edge
        ya, yb = sorted((edge - outward * t["grip"], edge + outward * (t["rail_t"] + t["clear"])))
        rail = box(x0, xs1, ya, yb, -100.0, rail_z1)   # clipped to the envelope -> fuses into the curved wall
        # 45° wedge under each rail: the full rail depth for the bottom rail, and only the gap
        # behind the board for the top rail (its underside faces the board)
        wz = rail_z1 if outward < 0 else gz0 - 0.5
        rail = rail.fuse(wedge_under(x0, xs1, ya, wz))
        # groove the board edge slides in (open at -x, closed by the stop at +x)
        ga, gb = sorted((edge - outward * (t["grip"] + 1), edge + outward * t["clear"]))
        groove = box(x0 - 1, x1 + t["clear"], ga, gb, gz0, gz1)
        rear = rear.fuse(rail.intersect(envelope)).cut(groove)
    return rear


def ir_board_rects(y0, h):
    m = IR_FRONT; b = m["board"]; out = {}
    for name, c in m["boards"].items():
        bx0, bx1 = sorted((c["header_x"], c["header_x"] + c["dir"] * b["l"]))
        if c["level"] == "top":
            by1 = y0 + h - m["edge_gap"]; by0 = by1 - b["w"]
        else:
            by0 = y0 + m["edge_gap"]; by1 = by0 + b["w"]
        out[name] = (bx0, bx1, by0, by1, c)
    return out


def add_ir_mount(front, envelope, y0, h):
    """Flat pads, screw bosses and sensor holes for the IR boards. Returns (front, board_info)."""
    m = IR_FRONT; b = m["board"]; info = {}
    for name, (bx0, bx1, by0, by1, c) in ir_board_rects(y0, h).items():
        # the nose wall's inner face over the board width (z window skips the front clip arms)
        sl = front.intersect(box(bx0, bx1, (by0 + by1) / 2 - 0.5, (by0 + by1) / 2 + 0.5, 87.5, 120))
        plane = min(s.BoundingBox().zmin for s in sl.Solids()) - m["pad_min"]   # flat face the board sits against
        px0, px1 = (c["header_x"], bx1 + 1) if c["dir"] > 0 else (bx0 - 1, c["header_x"])   # flush at the header edge
        pad = box(px0, px1, max(by0 - 1, y0), min(by1 + 1, y0 + h), plane, plane + 14).intersect(envelope)
        front = front.fuse(pad)
        hx = c["header_x"] + c["dir"] * b["hole_in"]
        cy = (by0 + by1) / 2
        for hy in (cy - b["hole_pitch"] / 2, cy + b["hole_pitch"] / 2):
            front = front.fuse(cq.Solid.makeCylinder(m["boss_d"] / 2, m["standoff"] + 0.01,
                                                     cq.Vector(hx, hy, plane - m["standoff"]), cq.Vector(0, 0, 1)))
            front = front.cut(cq.Solid.makeCylinder(m["pilot"] / 2, m["standoff"] + m["pad_min"] + 2.4 - 0.8,
                                                    cq.Vector(hx, hy, plane - m["standoff"] - 0.1), cq.Vector(0, 0, 1)))
        end_x = c["header_x"] + c["dir"] * b["l"]
        for ry in (by0 + 2.0, by1 - 2.0):                       # rests at the sensor end
            front = front.fuse(cq.Solid.makeCylinder(1.2, m["standoff"] + 0.01,
                                                     cq.Vector(end_x - c["dir"] * 2.0, ry, plane - m["standoff"]), cq.Vector(0, 0, 1)))
        hole = m[f"{name}_hole"]; sx = end_x - c["dir"] * m["sensor_from_end"]
        r = min(hole["w"], hole["h"]) / 2
        cut = (cq.Workplane("XY").box(hole["w"], hole["h"], 40).edges("|Z").fillet(r - 0.01)
               .translate((sx, cy, plane + 10))).val()
        front = front.cut(cut)
        info[name] = dict(rect=(bx0, bx1, by0, by1), plane=plane, sensor=(sx, cy), dir=c["dir"], header_x=c["header_x"])
    return front, info


def add_pi_shelf(rear, envelope, y0):
    m = PI_SHELF; (x0, x1), (z0, z1) = m["x"], m["z"]; g = m["margin"]
    shelf = box(m["reach_x"], x1 + g, y0, y0 + m["t"], -120, z1 + g).intersect(envelope)
    rear = rear.fuse(shelf)
    top = y0 + m["t"]
    for hx in (x0 + m["hole_in"], x1 - m["hole_in"]):
        for hz in (z0 + m["hole_in"], z1 - m["hole_in"]):
            rear = rear.fuse(cq.Solid.makeCylinder(m["boss_d"] / 2, m["boss_h"] + 0.01, cq.Vector(hx, top - 0.01, hz), cq.Vector(0, 1, 0)))
            rear = rear.cut(cq.Solid.makeCylinder(m["pilot"] / 2, m["boss_h"] + m["t"], cq.Vector(hx, y0 + 0.6, hz), cq.Vector(0, 1, 0)))
    return rear


def build():
    top_w, bot_w = load_plates()
    h = (GAP_TOP_Y - GAP_BOTTOM_Y) - HEIGHT_CLEARANCE
    y0 = GAP_BOTTOM_Y + HEIGHT_CLEARANCE / 2
    y1 = y0 + h

    outer = offset_prism(top_w, bot_w, y0, h, EDGE_INSET)
    # features fused onto the wall are trimmed 1 mm inside its outer face, so they end buried in
    # the wall instead of sharing its curved outer surface (coincident curved faces break the boolean)
    buried = offset_prism(top_w, bot_w, y0, h, EDGE_INSET + 1.0)
    inner = offset_prism(top_w, bot_w, y0 - 1, h + 2, EDGE_INSET + WALL)
    ring = outer.cut(inner)
    ring_rear = outer.cut(offset_prism(top_w, bot_w, y0 - 1, h + 2, EDGE_INSET + REAR_WALL))
    envelope = outer  # nothing may stick out past the inset plate edge

    def with_clips(wall, standoffs, inward=None, keep=None):
        for cx, cz in standoffs:
            for cy0 in ((y0,) if CLIP_H is None else (y0, y1 - CLIP_H)):
                arm = clip_with_arm(cx, cz, wall, cy0, y1 if CLIP_H is None else cy0 + CLIP_H, inward).intersect(envelope)
                if keep is not None:
                    arm = arm.intersect(keep)
                wall = wall.fuse(arm)
        return wall.clean()

    # rear: everything behind REAR_END_Z
    rear = ring_rear.intersect(box(-200, 200, y0 - 1, y1 + 1, -200, REAR_END_Z))
    # rear clips open straight forward so the whole U slides forward onto both standoffs at once
    rear = with_clips(rear, REAR_STANDOFFS, inward=(0.0, 1.0))
    for i in range(VENT_SLOTS):
        vy = y0 + h / 2 + (i - (VENT_SLOTS - 1) / 2) * VENT_PITCH
        for sx in (-1, 1):
            rear = rear.cut(box(min(sx * 70, sx * 95), max(sx * 70, sx * 95), vy - VENT_H / 2, vy + VENT_H / 2,
                                VENT_CENTER_Z - VENT_W / 2, VENT_CENTER_Z + VENT_W / 2))
    cn = CABLE_NOTCH
    if cn:
        rear = rear.cut(box(cn["x"] - cn["width"] / 2, cn["x"] + cn["width"] / 2, y0 - 1, y0 + cn["height"], -200, REAR_END_Z))
    tn = TOP_CABLE_NOTCH
    if tn:
        rear = rear.cut(cq.Solid.makeCylinder(tn["r"], 60, cq.Vector(tn["x"], y1, -120), cq.Vector(0, 0, 1)))
    dn = DISPLAY_WIRE_NOTCH
    if dn:
        rear = rear.cut(box(-100, -70, y1 - dn["depth"], y1 + 1, dn["z"][0], dn["z"][1]))
    if FINGER_PULLS:
        rear = add_finger_pulls(rear, top_w, bot_w, y0, h, "pads")  # before the holder: its board sits off the pad
    rear = add_term_holder(rear, buried, y0, h)
    rear = add_pi_shelf(rear, buried, y0)
    if ANTENNA:
        rear = add_antenna_clip(rear, buried, y0)
    if CHARGE_JACK:
        rear = add_charge_jack(rear, buried, y0, h)
    if FINGER_PULLS:
        rear = add_finger_pulls(rear, top_w, bot_w, y0, h, "cuts")
    if ZIP_PULLS:
        rear = add_zip_pulls(rear, y0, y1)

    # front: nose, between the wheel notches
    front = ring.intersect(box(-FRONT_HALF_WIDTH, FRONT_HALF_WIDTH, y0 - 1, y1 + 1, FRONT_START_Z, 200))
    # front standoffs sit ~1.7 mm ahead of the motor brackets (z 78): clips open straight back
    # and are trimmed at the bracket face, leaving a 4.4 mm snap opening behind each standoff
    front = with_clips(front, FRONT_STANDOFFS, inward=(0.0, -1.0),
                       keep=box(-200, 200, y0 - 1, y1 + 1, MOTOR_BRACKET_FRONT_Z + 0.4, 200))
    if IR_ON_FRONT_PANEL:
        front, _ = add_ir_mount(front, buried, y0, h)
    return rear, front, (y0, y1)


def export_stl(shape, path):
    """Export an STL, retrying finer/coarser tessellations until the mesh is watertight."""
    import trimesh
    for tol, ang in ((0.02, 0.05), (0.01, 0.05), (0.05, 0.1), (0.015, 0.03), (0.1, 0.2)):
        cq.exporters.export(shape, str(path), tolerance=tol, angularTolerance=ang)
        if trimesh.load(str(path)).is_watertight:
            return tol
    raise RuntimeError(f"could not export a watertight mesh for {path}")


def for_printing(solid, y0):
    """Rotate so the footprint lies on the bed (STEP +y -> print +Z) and sit it at Z=0."""
    s = solid.translate(cq.Vector(0, -y0, 0)).rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90)
    bb = s.BoundingBox()
    return s.translate(cq.Vector(-bb.center.x, -bb.center.y, -bb.zmin))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rear, front, (y0, y1) = build()
    for name, s in (("panel_rear", rear), ("panel_front", front)):
        cq.exporters.export(s, str(OUT / f"{name}_in_place.step"))      # in rover coordinates
        p = for_printing(s, y0)
        export_stl(p, OUT / f"{name}.stl")
        bb = p.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {s.Volume() / 1000:.1f} cm³")


if __name__ == "__main__":
    main()
