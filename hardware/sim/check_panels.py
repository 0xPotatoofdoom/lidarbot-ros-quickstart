"""Clearance check: distance from each exported panel to every nearby rover part (STEP shells)."""
import json
import cadquery as cq
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

r = STEPControl_Reader(); r.ReadFile("cad/yahboom/microros_v2_ptz.step"); r.TransferRoots()
shells = []; e = TopExp_Explorer(r.OneShape(), TopAbs_SHELL)
while e.More(): shells.append(e.Current()); e.Next()
parts = json.load(open("cad/yahboom/microros_v2_ptz.parts.json"))
import sys
names = sys.argv[1:] or ["panel_rear", "panel_front"]
for n in names:
    s = cq.importers.importStep(f"cad/out/{n}_in_place.step").val(); b = s.BoundingBox()
    print(n)
    for p in parts:
        x0, y0, z0, x1, y1, z1 = p["bbox"]
        if x1 < b.xmin - 3 or x0 > b.xmax + 3 or y1 < b.ymin - 3 or y0 > b.ymax + 3 or z1 < b.zmin - 3 or z0 > b.zmax + 3:
            continue
        d = BRepExtrema_DistShapeShape(s.wrapped, shells[p["id"]]); d.Perform()
        if d.Value() < 1.5:
            flag = "  <-- TOUCHING" if d.Value() < 0.05 else ""
            print(f"   {d.Value():5.2f} mm  shell {p['id']:>4} x[{x0},{x1}] y[{y0},{y1}] z[{z0},{z1}]{flag}")
