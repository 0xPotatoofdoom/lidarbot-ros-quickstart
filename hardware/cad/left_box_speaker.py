"""Left power box lid with a speaker and a MAX98357A I2S amp (replaces left_box_lid; same base).

Speaker (measured): Ø36 x 2.5 mm front rim, then the basket tapers from Ø31.5 to Ø28 over 8 mm,
then a Ø18 x 4 mm magnet; no mounting ears. It drops in from the TOP through a hole in the lid, its
rim resting on the lid, and a grille bezel screwed down over it (two M2 self-tappers into
bosses under the lid) clamps the rim. It can't hang under the lid: the lid is a trapezoid (the
outer edge follows the plate's diagonal), only ~30 mm wide inside at the rear, and the DC plug in
the jack fills the front inboard corner. So it sits at the front outboard corner (best of a search
over the lid), its basket ~1.4 mm clear of the lid's lip and only the magnet down at the plug's height.

Amp: 18 x 19 mm board flat under the rear half of the lid, on two M2 self-tapping posts 13 mm apart;
the holes are along one 18 mm edge, their edges 1 mm in from it (centres 2.2 mm in, Ø2.4 assumed).
That edge is at the back; the board reaches forward toward the speaker.

Riser: the first print hung too low and hit the barrel jacks, so the lid now stands RAISE (7 mm) taller
on a riser wall flush with the box's walls; the lip under it is unchanged. Nothing under the lid now
reaches below the lip's bottom (y 41), as with the plain lid that fit. The taller bezel would then hit the
Swiffer clip-on bracket (its edge drops to y 54.1 at x 37.2), so the inboard ear moved from 180 to 215 deg
(1.85 mm clear) and the bosses are 3.5 mm (0.5 mm above the amp board's front edge).

Lip: 0.1 mm per side bigger than the other lids (LID_CLEARANCE 0.0): the plain left lid's 0.1 was
too loose a friction fit on this box.

Prints: lid top face down as before (bosses and posts grow up from it); bezel grille face down
(ears are full height, so nothing overhangs).
Usage: .venv/bin/python cad/left_box_speaker.py -> cad/out/left_box_lid_speaker.stl, speaker_bezel.stl
"""
import math
from pathlib import Path

import cadquery as cq

import left_box as L
import sensor_box as S
import side_panels as P

OUT = Path(__file__).resolve().parent / "out"

SPK = dict(d=36.0, rim_h=2.5, taper=(31.5, 28.0, 8.0), magnet=(18.0, 4.0), cx=62.0, cz=-16.0)
HOLE_D = 32.1                                   # in the lid, for the Ø31.5 basket
BEZEL = dict(wall=1.6, plate=1.2, clamp=0.2, grille_r=14.0, hole=1.8, pitch=3.0,
             ear_w=6.0, ear_r=23.0, ears=(215.0, 270.0))    # ears' directions: 0 = +x, 90 = +z (front)
SCREW = dict(clear=2.4, head_d=4.2, pilot=1.7, boss_d=5.5, boss_h=3.5)       # M2 self-tapping
LID_CLEARANCE = 0.0                              # lip to box wall, per side
RAISE = 7.0                                      # riser wall: the lid's top sits this far above the box top, so
                                                 # the magnet, amp and bosses stay above the lip's bottom (y 41)
AMP = dict(w=18.0, d=19.0, t=1.6, parts=3.0,     # board (measured); parts: tallest part under it
           pitch=13.0, hole_in=2.2, cx=46.5, z0=-50.0,   # holes along the rear 18 mm edge (z0), 2.2 mm in
           post_h=4.0, post_d=4.5)


def at(r, deg, cx, cz):
    a = math.radians(deg)
    return cx + r * math.cos(a), cz + r * math.sin(a)


def speaker_lid(lid, under):
    """under: y of the lid's underside; the top is under + LID_T."""
    s, b, sc = SPK, BEZEL, SCREW
    top = under + S.LID_T
    lid = lid.cut(cq.Solid.makeCylinder(HOLE_D / 2, 10, cq.Vector(s["cx"], under - 5, s["cz"]), cq.Vector(0, 1, 0)))
    for deg in b["ears"]:
        x, z = at(b["ear_r"], deg, s["cx"], s["cz"])
        lid = lid.fuse(cq.Solid.makeCylinder(sc["boss_d"] / 2, sc["boss_h"] + 0.01, cq.Vector(x, under + 0.01, z),
                                             cq.Vector(0, -1, 0)))
        lid = lid.cut(cq.Solid.makeCylinder(sc["pilot"] / 2, S.LID_T + sc["boss_h"] - 0.6, cq.Vector(x, top + 0.01, z),
                                            cq.Vector(0, -1, 0)))
    a = AMP
    hz = a["z0"] + a["hole_in"]
    for hx in (a["cx"] - a["pitch"] / 2, a["cx"] + a["pitch"] / 2):
        lid = lid.fuse(cq.Solid.makeCylinder(a["post_d"] / 2, a["post_h"] + 0.01, cq.Vector(hx, under + 0.01, hz),
                                             cq.Vector(0, -1, 0)))
        lid = lid.cut(cq.Solid.makeCylinder(sc["pilot"] / 2, a["post_h"] + S.LID_T - 0.6,
                                            cq.Vector(hx, under - a["post_h"] - 0.01, hz), cq.Vector(0, 1, 0)))
    yb = under - a["post_h"]
    board = P.box(a["cx"] - a["w"] / 2, a["cx"] + a["w"] / 2, yb - a["t"] - a["parts"], yb,
                  a["z0"], a["z0"] + a["d"])
    d0, d1, tl = s["taper"]
    md, mh = s["magnet"]
    dn = cq.Vector(0, -1, 0)
    speaker = (cq.Solid.makeCylinder(s["d"] / 2, s["rim_h"], cq.Vector(s["cx"], top, s["cz"]), cq.Vector(0, 1, 0))
               .fuse(cq.Solid.makeCone(d0 / 2, d1 / 2, tl, cq.Vector(s["cx"], top, s["cz"]), dn))
               .fuse(cq.Solid.makeCylinder(md / 2, mh, cq.Vector(s["cx"], top - tl, s["cz"]), dn)))
    return lid.clean(), dict(speaker=speaker, amp=board), top


def raised(lid, total_h):
    """The plain lid's lip, a riser wall RAISE tall on the box's walls, and the top on that (lid is unused:
    the lip is rebuilt 0.5 mm taller so it overlaps the riser instead of touching it face to face)."""
    top_w, _ = P.load_plates()
    d, ins = S.LID_LIP_DEPTH, S.EDGE_INSET + S.WALL + LID_CLEARANCE
    lip = S.rounded(S.footprint_prism(top_w, total_h - d, d + 0.5, ins), max(0.5, S.CORNER_R - S.WALL)).cut(
        S.footprint_prism(top_w, total_h - d - 1, d + 2, ins + S.LID_LIP_T))
    shell = S.rounded(S.footprint_prism(top_w, total_h, RAISE + S.LID_T, S.EDGE_INSET), S.CORNER_R)
    hollow = S.rounded(S.footprint_prism(top_w, total_h - 0.01, RAISE + 0.01, ins + 0.6),
                       max(0.5, S.CORNER_R - S.WALL - 0.6))
    return shell.cut(hollow).fuse(lip).clean()


def bezel(top):
    s, b, sc = SPK, BEZEL, SCREW
    skirt = s["rim_h"] - b["clamp"]                 # a little short so the screws clamp the rim
    ro = s["d"] / 2 + 0.3 + b["wall"]
    y0, y1 = top, top + skirt + b["plate"]
    c = cq.Vector(s["cx"], y0, s["cz"])
    up = cq.Vector(0, 1, 0)
    bz = cq.Solid.makeCylinder(ro, y1 - y0, c, up)
    bz = bz.cut(cq.Solid.makeCylinder(s["d"] / 2 + 0.3, skirt, cq.Vector(s["cx"], y0 - 0.01, s["cz"]), up))
    for deg in b["ears"]:
        x, z = at(b["ear_r"], deg, s["cx"], s["cz"])
        ear = P.box(ro - 1.0, b["ear_r"] + b["ear_w"] / 2, y0, y1, -b["ear_w"] / 2, b["ear_w"] / 2)
        ear = ear.fuse(cq.Solid.makeCylinder(b["ear_w"] / 2, y1 - y0, cq.Vector(b["ear_r"], y0, 0), up))
        ear = ear.rotate(cq.Vector(0, 0, 0), up, -deg).translate(cq.Vector(s["cx"], 0, s["cz"]))
        bz = bz.fuse(ear)
        bz = bz.cut(cq.Solid.makeCylinder(sc["clear"] / 2, 20, cq.Vector(x, y0 - 5, z), up))
    # grille: hex holes over the cone, solid ring over the rim
    n = int(b["grille_r"] / b["pitch"]) + 2
    for j in range(-n, n + 1):
        for i in range(-n, n + 1):
            x = (i + 0.5 * (j % 2)) * b["pitch"]
            z = j * b["pitch"] * math.sqrt(3) / 2
            if math.hypot(x, z) + b["hole"] / 2 <= b["grille_r"]:
                bz = bz.cut(cq.Solid.makeCylinder(b["hole"] / 2, 20, cq.Vector(s["cx"] + x, y0 - 5, s["cz"] + z), up))
    return bz.clean()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    base, lid, total_h = L.build(LID_CLEARANCE)
    lid = raised(lid, total_h)
    lid, parts, top = speaker_lid(lid, total_h + RAISE)
    bz = bezel(top)
    print("valid:", lid.isValid(), bz.isValid())
    cq.exporters.export(lid.fuse(bz), str(OUT / "left_box_lid_speaker_in_place.step"))
    cq.exporters.export(parts["speaker"].fuse(parts["amp"]), str(OUT / "left_box_lid_speaker_contents_in_place.step"))
    P.export_stl(S.to_print(lid, True), OUT / "left_box_lid_speaker.stl")
    P.export_stl(S.to_print(bz, True), OUT / "speaker_bezel.stl")
    for name, sh in (("left_box_lid_speaker", lid), ("speaker_bezel", bz)):
        bb = sh.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {sh.Volume() / 1000:.1f} cm³")
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape as D

    def gap(a, b):
        d = D(a.wrapped, b.wrapped); d.Perform()
        return d.Value()

    def ov(a, b):
        return a.intersect(b).Volume()
    plug = L.contents(total_h)
    body = parts["speaker"].cut(cq.Solid.makeCylinder(30, 10, cq.Vector(SPK["cx"], total_h - 0.01, SPK["cz"]),
                                                      cq.Vector(0, 1, 0)))   # the part inside the box
    lid_rest = lid.cut(cq.Solid.makeCylinder(HOLE_D / 2 + 0.5, S.LID_T + 0.02,
                                             cq.Vector(SPK["cx"], total_h - 0.01, SPK["cz"]), cq.Vector(0, 1, 0)))
    print(f"  speaker body: to base {gap(body, base):.2f}, DC plug {gap(body, plug):.2f}, lid lip/bosses "
          f"{gap(body, lid_rest):.2f}, amp {gap(body, parts['amp']):.2f} mm")
    print(f"  amp board: to base {gap(parts['amp'], base):.2f}, DC plug {gap(parts['amp'], plug):.2f}, "
          f"lid {ov(parts['amp'], lid):.2f} mm³ overlap")
    print(f"  speaker rim to bezel {ov(parts['speaker'], bz):.2f} mm³ overlap (want 0), lid {ov(parts['speaker'], lid):.2f}")
    print(f"  lid overlaps base {ov(lid, base):.2f} mm³, bezel overlaps lid {ov(bz, lid):.2f} mm³")
    low = {k: v.BoundingBox().ymin for k, v in (("magnet", parts["speaker"]), ("amp parts", parts["amp"]))}
    print(f"  lowest: lip {lid.BoundingBox().ymin:.1f}, " + ", ".join(f"{k} {v:.1f}" for k, v in low.items())
          + f"; lid top {top:.1f}, bezel top {bz.BoundingBox().ymax:.1f} (lidar plate underside 56.7)")
    bb = bz.BoundingBox()
    lt = lid.BoundingBox()
    print(f"  bezel x {bb.xmin:.1f}..{bb.xmax:.1f} z {bb.zmin:.1f}..{bb.zmax:.1f} (lid x {lt.xmin:.1f}..{lt.xmax:.1f} "
          f"z {lt.zmin:.1f}..{lt.zmax:.1f}); bezel on the lid's top: {ov(bz.translate(cq.Vector(0, -1, 0)), lid) / max(1e-6, bz.translate(cq.Vector(0, -1, 0)).intersect(P.box(0, 200, top - 1, top, -200, 200)).Volume()) * 100:.0f} % supported")


if __name__ == "__main__":
    main()
