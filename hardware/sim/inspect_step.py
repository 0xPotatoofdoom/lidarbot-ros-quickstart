"""Index the shells of a surface-model STEP with world bounding boxes (mm).

The Yahboom STEP exports are shell (surface) models with no solids or names, so each
shell is indexed by bbox and surface area. Writes <step>.parts.json for later scripts.
Usage: python sim/inspect_step.py cad/yahboom/microros_v2_ptz.step
"""
import json
import sys
from pathlib import Path

from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SHELL
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

path = Path(sys.argv[1])
r = STEPControl_Reader()
r.ReadFile(str(path))
r.TransferRoots()
shape = r.OneShape()

parts = []
e = TopExp_Explorer(shape, TopAbs_SHELL)
while e.More():
    s = e.Current()
    b = Bnd_Box()
    BRepBndLib.Add_s(s, b, False)
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(s, g)
    c = g.CentreOfMass()
    parts.append({"id": len(parts), "bbox": [round(v, 1) for v in b.Get()],
                  "area": round(g.Mass(), 1), "centroid": [round(c.X(), 1), round(c.Y(), 1), round(c.Z(), 1)]})
    e.Next()
path.with_suffix(".parts.json").write_text(json.dumps(parts))
print(len(parts), "shells")
