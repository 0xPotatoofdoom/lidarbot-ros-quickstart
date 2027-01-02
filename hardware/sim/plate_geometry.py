"""Extract the two main chassis plates' outlines and holes from the Yahboom STEP.

Writes cad/yahboom/plates.json with, for each plate: y range, outer outline polyline (x, z)
and holes (centre x, z, diameter) — plus the bounding boxes of everything between the plates.
Usage: .venv/bin/python sim/plate_geometry.py
"""
import json
import math
from pathlib import Path

from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL, TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Circle
from OCP.BRepTools import BRepTools
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

ROOT = Path(__file__).resolve().parent.parent
STEP = ROOT / "cad/yahboom/microros_v2_ptz.step"
PLATES = {"top": 11, "bottom": 821}   # shell ids from inspect_step.py


def shells(shape):
    out = []
    e = TopExp_Explorer(shape, TopAbs_SHELL)
    while e.More():
        out.append(e.Current())
        e.Next()
    return out


def wire_points(wire, defl=0.2):
    pts = []
    e = TopExp_Explorer(wire, TopAbs_EDGE)
    while e.More():
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e.Current()))
        d = GCPnts_QuasiUniformDeflection(c, defl)
        for i in range(1, d.NbPoints() + 1):
            p = d.Value(i)
            pts.append((round(p.X(), 2), round(p.Z(), 2)))
        e.Next()
    return pts


def wire_circle(wire):
    """If the wire is a single circle (or circle arcs), return (cx, cz, d)."""
    e = TopExp_Explorer(wire, TopAbs_EDGE)
    circles = []
    while e.More():
        c = BRepAdaptor_Curve(TopoDS.Edge_s(e.Current()))
        if c.GetType() != GeomAbs_Circle:
            return None
        ci = c.Circle()
        circles.append((ci.Location().X(), ci.Location().Z(), 2 * ci.Radius()))
        e.Next()
    if not circles:
        return None
    cx, cz, d = circles[0]
    if all(abs(a[0] - cx) < 0.05 and abs(a[1] - cz) < 0.05 for a in circles):
        return (round(cx, 2), round(cz, 2), round(d, 2))
    return None


def polygon_area(pts):
    return 0.5 * abs(sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts))))


def plate_info(shell):
    # pick the largest horizontal planar face
    best = None
    e = TopExp_Explorer(shell, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current())
        s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Plane and abs(s.Plane().Axis().Direction().Y()) > 0.99:
            g = GProp_GProps()
            BRepGProp.SurfaceProperties_s(f, g)
            if best is None or g.Mass() > best[1]:
                best = (f, g.Mass(), s.Plane().Location().Y())
        e.Next()
    face, area, y = best
    outer = BRepTools.OuterWire_s(face)
    outline, holes, cutouts = None, [], []
    e = TopExp_Explorer(face, TopAbs_WIRE)
    while e.More():
        w = TopoDS.Wire_s(e.Current())
        if w.IsSame(outer):
            outline = wire_points(w)
        else:
            c = wire_circle(w)
            if c:
                holes.append(c)
            else:
                pts = wire_points(w)
                cutouts.append({"bbox": [min(p[0] for p in pts), min(p[1] for p in pts),
                                         max(p[0] for p in pts), max(p[1] for p in pts)],
                                "points": pts})
        e.Next()
    return {"face_y": round(y, 2), "face_area": round(area, 1), "outline": outline,
            "holes": sorted(holes), "cutouts": cutouts}


def main():
    r = STEPControl_Reader()
    r.ReadFile(str(STEP))
    r.TransferRoots()
    sh = shells(r.OneShape())
    out = {}
    for name, sid in PLATES.items():
        info = plate_info(sh[sid])
        out[name] = info
        xs = [p[0] for p in info["outline"]]
        zs = [p[1] for p in info["outline"]]
        print(f"{name}: face y={info['face_y']}  outline x[{min(xs):.1f},{max(xs):.1f}] z[{min(zs):.1f},{max(zs):.1f}] "
              f"{len(info['outline'])} pts, area {polygon_area(info['outline']):.0f} mm²")
        print(f"  {len(info['holes'])} round holes; diameters: "
              f"{sorted(set(h[2] for h in info['holes']))}")
        for c in info["cutouts"]:
            print(f"  cutout bbox x[{c['bbox'][0]:.1f},{c['bbox'][2]:.1f}] z[{c['bbox'][1]:.1f},{c['bbox'][3]:.1f}]")

    parts = json.loads((ROOT / "cad/yahboom/microros_v2_ptz.parts.json").read_text())
    between = [p for p in parts if p["bbox"][1] < -2.5 and p["bbox"][4] > -46.5 and p["area"] > 40]
    out["between"] = between
    (ROOT / "cad/yahboom/plates.json").write_text(json.dumps(out))
    print(f"{len(between)} shells between the plates")


if __name__ == "__main__":
    main()
