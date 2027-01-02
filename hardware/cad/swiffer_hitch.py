"""Swiffer tow hitch: pulls a Swiffer Sweeper head behind the rover by its bottom pole section.

Hitched BELOW the lidar, so nothing crosses the scan: a frame snaps onto the lidar mounting plate (70 x
61 x 3 mm on the tower standoffs, top at y 59.7, edges x +-35, z -68.5..-7.5), round the lidar (drops
through its cutout) and leaving the board's OLED visible through a window; no screws. An arm runs back at
plate level, over the USB and power cables leaving the board's rear edge (y 27..35), to a vertical
swivel behind the rover's outline (top plate edge z -87).

  mount   snap-on frame + arm: hook the rear lip under the plate's back edge, press the front down
          until the front-corner and side clips click. Pry a side clip out to remove.
  yoke    swivels under the arm's end on an M3 bolt (YAW): the pole follows the rover's turns
  socket  the pole's top end plugs in (a 17.5 mm tube, 50 mm long, spring button 28 mm from its
          end, measured 2026-12-21) and clicks into BUTTON; hinges in the yoke on an M3 bolt (PIN) so
          the pole's angle can change. The Swiffer head's own floor joint does the rest.

Hardware: M3 x 16 + nylock (swivel), 2x M3 x 12 (hinge, self-tapping into the socket lug) or M3 x 35 + nut, M3 x 10 (yaw stop post, self-tapping
into the yoke's tongue from below).
Prints (no supports): mount upside down (flat top on the bed), yoke upside down (top plate on the
bed), socket mouth down (closed end and lug up).
STEP axes: x lateral, y up (top plate face y 0, floor y -72.3), z forward.
Usage: .venv/bin/python cad/swiffer_hitch.py [--check]
"""
import math
import sys
from pathlib import Path

import cadquery as cq

import side_panels as P

OUT = Path(__file__).resolve().parent / "out"

LIDAR_PLATE = dict(top=59.7, bottom=56.7, rear=-68.5, front=-7.5, half_w=35.0)
# the lidar: a 38.5 mm square base (x +-19.25, rear face z -47.4) about 1 mm from the plate's front
# edge; its head is up to 40 mm across (x +-20, rear z -48)
M3 = 3.4                         # clearance hole
# Snap-on frame over the lidar plate (no screws): a flat plate with a square cutout, open at the front,
# that the lidar drops through and a window over the board's OLED (x -0.5..27.5, z -59.7..-45.7, 20 mm under the plate),
# gripping the plate's edges: a hook under the rear edge (hook it first), snap clips at the front
# corners and on both sides. Pockets underneath clear the plate's four screw heads.
FRAME = dict(t=5.0, cut_half_w=21.0, cut_rear=-49.0, gap=0.25, wall=2.0, under_gap=0.2, corner_r=3.0)
OLED_WIN = dict(x0=-1.5, x1=29.0, z0=-61.0, z1=-44.0)
HEADS = [(-29.0, -13.5), (29.0, -13.5), (-29.0, -62.5), (29.0, -62.5)]
HEAD_POCKET = dict(d=8.5, h=2.6)
CATCH = dict(hook=1.5, snap=0.8)
ARM = dict(w=20.0, t=FRAME["t"], end_r=10.0)
YAW = dict(z=-100.0)             # swivel axis (x 0): 13 mm behind the top plate's rear edge
GAP = 0.3                        # between moving parts
YOKE = dict(top_t=6.0, cheek_t=4.5, half_l=8.0)
PIN = dict(y=36.0)               # hinge axis (along x) under the swivel
LUG = dict(w=20.0, t=12.0, len=12.0)        # socket's hinge lug: pin to the socket's closed end
POLE_D = 17.5
SOCKET = dict(bore=POLE_D + 0.5, wall=2.6, depth=51.0, end_t=3.0, chamfer=1.5)
BUTTON = dict(from_end=28.0, d=7.0)          # from the pole's end (the socket's inner end face)
REST_PITCH = 12.0                # deg below horizontal: the pole's angle on the floor (hinge is free)
# Yaw stops at about +-95 deg: past ~105 deg the pole would swing over the rover into the lidar tower
# (a jackknife, e.g. spinning in place). The stop post is an M3 x 10 screw driven up through the
# yoke's tongue from below (pilot hole, self-tapping), standing 4 mm proud; it meets a crossbar on the
# arm. A screw rather than a printed post so the yoke prints flat, top plate down.
STOP = dict(r=14.0, post_d=3.0, post_h=4.0, pilot=2.6, bar_half_w=18.0, bar_z0=2.5, bar_l=6.0, tongue_w=8.0)

ARM_BOTTOM = LIDAR_PLATE["top"]
ARM_TOP = ARM_BOTTOM + ARM["t"]
YOKE_TOP = ARM_BOTTOM - GAP
YOKE_TOP_BOTTOM = YOKE_TOP - YOKE["top_t"]
CHEEK_IN = LUG["w"] / 2 + GAP
CHEEK_OUT = CHEEK_IN + YOKE["cheek_t"]
SOCKET_OD = SOCKET["bore"] + 2 * SOCKET["wall"]


def ycyl(r, y0, h, x=0.0, z=0.0):
    return cq.Solid.makeCylinder(r, h, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))


def xcyl(r, x0, length, y, z):
    return cq.Solid.makeCylinder(r, length, cq.Vector(x0, y, z), cq.Vector(1, 0, 0))


def edge_clip(e, a, b, catch):
    """Clip for a plate edge at x = e with the outside towards +x, spanning z a..b: a wall down past the
    plate and a lip under it, its underside ramped 45 deg so it rides over the edge and snaps."""
    F = FRAME
    c, top, lip_top = F["gap"], ARM_BOTTOM + F["t"], LIDAR_PLATE["bottom"] - F["under_gap"]
    bot = lip_top - (catch + c) - 0.6
    pts = [(e + c + F["wall"], top), (e + c + F["wall"], bot), (e + c, bot),
           (e - catch, bot + catch + c), (e - catch, lip_top), (e + c, lip_top), (e + c, top)]
    return cq.Workplane("XY", origin=(0, 0, a)).polyline(pts).close().extrude(b - a).val()


def mount():
    """Snap-on frame + arm back to the swivel."""
    F, L = FRAME, LIDAR_PLATE
    o = F["gap"] + F["wall"]
    top = ARM_BOTTOM + F["t"]
    m = P.box(-L["half_w"] - o, L["half_w"] + o, ARM_BOTTOM, top, L["rear"] - o, L["front"] + o)
    m = cq.Workplane().add(m).edges("|Y").fillet(F["corner_r"]).val()
    arm = P.box(-ARM["w"] / 2, ARM["w"] / 2, ARM_BOTTOM, ARM_TOP, YAW["z"], L["rear"])
    end = ycyl(ARM["end_r"], ARM_BOTTOM, ARM["t"], z=YAW["z"])
    bar = P.box(-STOP["bar_half_w"], STOP["bar_half_w"], ARM_BOTTOM, ARM_TOP,
                YAW["z"] + STOP["bar_z0"], YAW["z"] + STOP["bar_z0"] + STOP["bar_l"])
    m = m.fuse(arm).fuse(end).fuse(bar)
    # clips: rear hook (full width between the corners), front corners, two per side
    hw, rz, fz = L["half_w"], -L["rear"], L["front"]
    clips = [edge_clip(rz, -hw + 4, hw - 4, CATCH["hook"]).rotate(cq.Vector(), cq.Vector(0, 1, 0), 90)]
    for x0, x1 in ((F["cut_half_w"] + 1.5, hw - 3), (-hw + 3, -F["cut_half_w"] - 1.5)):
        clips.append(edge_clip(fz, -x1, -x0, CATCH["snap"]).rotate(cq.Vector(), cq.Vector(0, 1, 0), -90))
    for z0, z1 in ((-54.0, -42.0), (-26.0, -14.0)):
        r = edge_clip(hw, z0, z1, CATCH["snap"])
        clips += [r, r.mirror("YZ")]
    for c in clips:
        m = m.fuse(c)
    cw = F["cut_half_w"]
    cut = P.box(-cw, cw, ARM_BOTTOM - 1, top + 1, F["cut_rear"], L["front"] + o + 1)
    m = m.cut(cq.Workplane().add(cut).edges("|Y").fillet(1.5).val())
    w = OLED_WIN
    win = P.box(w["x0"], w["x1"], ARM_BOTTOM - 1, top + 1, w["z0"], w["z1"])
    m = m.cut(cq.Workplane().add(win).edges("|Y").fillet(2.0).val())
    for x, z in HEADS:
        m = m.cut(ycyl(HEAD_POCKET["d"] / 2, ARM_BOTTOM - 1, HEAD_POCKET["h"] + 1, x=x, z=z))
    return m.cut(ycyl(M3 / 2, ARM_BOTTOM - 1, ARM["t"] + 2, z=YAW["z"])).clean()


def yoke(with_screw=True):
    """with_screw: include the stop screw's shank (for checks); False for the printed part."""
    hl = YOKE["half_l"]
    top = P.box(-CHEEK_OUT, CHEEK_OUT, YOKE_TOP_BOTTOM, YOKE_TOP, YAW["z"] - hl, YAW["z"] + hl)
    y = top
    for s in (-1, 1):
        x0, x1 = sorted((s * CHEEK_IN, s * CHEEK_OUT))
        cheek = P.box(x0, x1, PIN["y"] - hl, YOKE_TOP_BOTTOM + 0.01, YAW["z"] - hl, YAW["z"] + hl)
        cheek = cheek.fuse(xcyl(hl, x0, x1 - x0, PIN["y"], YAW["z"]))        # rounded bottom
        y = y.fuse(cheek.cut(P.box(x0 - 1, x1 + 1, PIN["y"] - hl - 1, PIN["y"], YAW["z"] - hl - 1,
                                   YAW["z"] + hl + 1)).fuse(xcyl(hl, x0, x1 - x0, PIN["y"], YAW["z"])))
    # stop: tongue back to the post, post up into the arm's height band (clear of its end disc)
    tz = YAW["z"] - STOP["r"]
    y = y.fuse(P.box(-STOP["tongue_w"] / 2, STOP["tongue_w"] / 2, YOKE_TOP_BOTTOM, YOKE_TOP, tz - 4.0,
                     YAW["z"] - hl + 0.01))
    y = y.fuse(ycyl(4.0, YOKE_TOP_BOTTOM, YOKE["top_t"], z=tz))              # round end round the screw
    if with_screw:
        y = y.fuse(ycyl(STOP["post_d"] / 2, YOKE_TOP_BOTTOM, YOKE["top_t"] + STOP["post_h"], z=tz))
    else:
        y = y.cut(ycyl(STOP["pilot"] / 2, YOKE_TOP_BOTTOM - 1, YOKE["top_t"] + 2, z=tz))
    y = y.cut(ycyl(M3 / 2, YOKE_TOP_BOTTOM - 1, YOKE["top_t"] + 2, z=YAW["z"]))
    return y.cut(xcyl(M3 / 2, -CHEEK_OUT - 1, 2 * CHEEK_OUT + 2, PIN["y"], YAW["z"])).clean()


def socket(pitch=REST_PITCH):
    """Built along -z (rearward) from the pin, then turned down by pitch degrees about the pin."""
    py, pz = PIN["y"], YAW["z"]
    L = LUG
    lug = P.box(-L["w"] / 2, L["w"] / 2, py - L["t"] / 2, py + L["t"] / 2, pz - L["len"] - 1, pz)
    lug = lug.fuse(xcyl(L["t"] / 2, -L["w"] / 2, L["w"], py, pz))
    z_end = pz - L["len"]                                  # closed end's outer face
    length = SOCKET["end_t"] + SOCKET["depth"]
    tube = cq.Solid.makeCylinder(SOCKET_OD / 2, length, cq.Vector(0, py, z_end), cq.Vector(0, 0, -1))
    s = lug.fuse(tube)
    z_in = z_end - SOCKET["end_t"]                         # inner end face: the pole's end stops here
    s = s.cut(cq.Solid.makeCylinder(SOCKET["bore"] / 2, SOCKET["depth"] + 1, cq.Vector(0, py, z_in),
                                    cq.Vector(0, 0, -1)))
    c = SOCKET["chamfer"]                                  # lead-in at the mouth (presses the button in)
    z_mouth = z_end - length
    s = s.cut(cq.Solid.makeCone(SOCKET["bore"] / 2 + c, SOCKET["bore"] / 2, c + 0.01,
                                cq.Vector(0, py, z_mouth - 0.01), cq.Vector(0, 0, 1)))
    zb = z_in - BUTTON["from_end"]
    s = s.cut(ycyl(BUTTON["d"] / 2, py, SOCKET_OD, z=zb))  # on top
    # hinge hole: a pilot in the lug's outer 8 mm each side, so two M3 x 12 (through the yoke's clearance
    # holes) self-tap ~7 mm in and the lug pivots with them; clear in the middle. An M3 x 35 + nut also fits.
    s = s.cut(xcyl(STOP["pilot"] / 2, -L["w"], 2 * L["w"], py, pz))
    s = s.cut(xcyl(M3 / 2, -L["w"] / 2 + 8, L["w"] - 16, py, pz))
    s = s.clean()
    return s.rotate(cq.Vector(0, py, pz), cq.Vector(1, py, pz), -pitch)    # +pitch = down


def pole(pitch=REST_PITCH, length=380.0):
    """The pole (for checks): its end at the socket's inner end face, running out of the mouth."""
    py, pz = PIN["y"], YAW["z"]
    z_in = pz - LUG["len"] - SOCKET["end_t"]
    p = cq.Solid.makeCylinder(POLE_D / 2, length, cq.Vector(0, py, z_in), cq.Vector(0, 0, -1))
    return p.rotate(cq.Vector(0, py, pz), cq.Vector(1, py, pz), -pitch)


def swung(s, yaw):
    return s.rotate(cq.Vector(0, 0, YAW["z"]), cq.Vector(0, 1, YAW["z"]), yaw)


def stop_angles():
    """Yaw angles where the yoke meets the mount (the stops), and its clearance through +-90."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    m, y = mount(), yoke()
    out = {}
    for yaw in list(range(0, 91, 15)) + list(range(92, 121, 2)):
        for sgn in (1, -1):
            d = BRepExtrema_DistShapeShape(swung(y, sgn * yaw).wrapped, m.wrapped); d.Perform()
            out[sgn * yaw] = d.Value()
    return out


def check():
    """Distances to the rover's STEP shells: the fixed mount, and yoke + socket + pole over the yaw range."""
    import json
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    r = STEPControl_Reader(); r.ReadFile(str(P.STEP)); r.TransferRoots()
    shells, e = [], TopExp_Explorer(r.OneShape(), TopAbs_SHELL)
    while e.More():
        shells.append(e.Current()); e.Next()
    parts = json.load(open(P.STEP.with_suffix(".parts.json")))
    for f in sorted(OUT.glob("*_in_place.step")):          # our printed parts on the rover
        if f.name.startswith("swiffer") or "contents" in f.name:
            continue
        sh = cq.importers.importStep(str(f)).val()
        b = sh.BoundingBox()
        parts.append(dict(id=len(shells), name=f.stem, bbox=[b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax]))
        shells.append(sh.wrapped)

    def nearest(s, skip=()):
        b, best = s.BoundingBox(), (1e9, None)
        for p in parts:
            x0, y0, z0, x1, y1, z1 = p["bbox"]
            if p["id"] in skip or x1 < b.xmin - 3 or x0 > b.xmax + 3 or y1 < b.ymin - 3 or y0 > b.ymax + 3 \
                    or z1 < b.zmin - 3 or z0 > b.zmax + 3:
                continue
            d = BRepExtrema_DistShapeShape(s.wrapped, shells[p["id"]]); d.Perform()
            if d.Value() < best[0]:
                best = (d.Value(), p)
        return best

    # the lidar plate itself (the frame sits on it) doesn't count
    plate_ids = {p["id"] for p in parts if abs(p["bbox"][4] - LIDAR_PLATE["top"]) < 0.05
                 and abs(p["bbox"][1] - LIDAR_PLATE["bottom"]) < 0.05}
    sa = stop_angles()
    print("yoke to mount by yaw: " + ", ".join(f"{a}: {v:.2f}" for a, v in sorted(sa.items())))
    d, p = nearest(mount(), plate_ids)
    print(f"mount: nearest rover part {d:.2f} mm (shell {p['id'] if p else '-'}: {p['bbox'] if p else ''})")
    for pitch in (0.0, REST_PITCH, 25.0):
        for yaw in (0, 90, 100, -90, -100):
            moving = swung(yoke().fuse(socket(pitch)).fuse(pole(pitch)), yaw)
            d, p = nearest(moving)
            flag = "  <-- HITS" if d < 0.05 else ""
            what = (p.get("name") or f"shell {p['id']} {[round(v, 1) for v in p['bbox']]}") if p else "nothing within 3 mm"
            print(f"pitch {pitch:4.0f}  yaw {yaw:5.0f}: " + (f"{d:6.2f} mm to {what}{flag}" if p else what))
    for pitch in (-30.0, -15.0, 0.0, REST_PITCH, 60.0, 90.0):
        s, y = socket(pitch), yoke()
        dd = BRepExtrema_DistShapeShape(s.wrapped, y.wrapped); dd.Perform()
        dm = BRepExtrema_DistShapeShape(s.wrapped, mount().wrapped); dm.Perform()
        print(f"socket at pitch {pitch:5.1f}: to yoke {dd.Value():.2f} mm, to mount {dm.Value():.2f} mm")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    m, y, s = mount(), yoke(with_screw=False), socket()
    for name, part in (("mount", m), ("yoke", y), ("socket", s)):
        print(f"{name}: valid {part.isValid()}, {part.Volume() / 1000:.1f} cm³ (~{part.Volume() / 1000 * 1.27:.0f} g PETG)")
    asm = cq.Compound.makeCompound([m, y, s])
    cq.exporters.export(asm, str(OUT / "swiffer_hitch_in_place.step"))
    cq.exporters.export(cq.Compound.makeCompound([asm, pole()]), str(OUT / "swiffer_hitch_with_pole.step"))
    # print orientations (bed z up)
    def to_bed(solid, angle):
        r = solid.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), angle) if angle else solid
        b = r.BoundingBox()
        return r.translate(cq.Vector(-b.center.x, -b.center.y, -b.zmin))
    P.export_stl(to_bed(m, -90), OUT / "swiffer_hitch_mount.stl")     # upside down, flat top on the bed
    P.export_stl(to_bed(y, -90), OUT / "swiffer_hitch_yoke.stl")      # upside down, top plate on the bed
    P.export_stl(to_bed(socket(0.0), 0), OUT / "swiffer_hitch_socket.stl")   # axis along z, mouth (-z) down
    if "--check" in sys.argv:
        check()


if __name__ == "__main__":
    main()
