"""Plan-view section of the panels at clip height over the plate outlines, plus a 3D view."""
import json
import cadquery as cq
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

d = json.load(open("cad/yahboom/plates.json"))
fig = plt.figure(figsize=(15, 7.5))
ax = fig.add_subplot(1, 2, 1)
for name, c in (("top", "#9aa4ad"), ("bottom", "#c9ced3")):
    o = d[name]["outline"]
    ax.scatter([p[0] for p in o], [p[1] for p in o], s=3, c=c)
for q in d["between"]:
    b = q["bbox"]
    if q["area"] > 300:
        ax.add_patch(plt.Rectangle((b[0], b[2]), b[3] - b[0], b[5] - b[2], fc="#bbb", alpha=0.25, ec="#888", lw=0.4))
for n, col in (("panel_rear", "#1f6feb"), ("panel_front", "#d1242f")):
    s = cq.importers.importStep(f"cad/out/{n}_in_place.step").val()
    for yc, alpha in ((-42.5, 1.0), (-24.5, 0.35)):     # through a clip / mid-height (vents, no clips)
        sec = s.intersect(cq.Solid.makeBox(400, 0.2, 400, pnt=cq.Vector(-200, yc, -200)))
        for f in sec.Faces():
            if abs(f.normalAt().y) > 0.9:
                for w in [f.outerWire()] + f.innerWires():
                    pts = np.array([[v.x, v.z] for v in (w.positionAt(t) for t in np.linspace(0, 1, 600))])
                    ax.fill(pts[:, 0], pts[:, 1], color=col, alpha=alpha * 0.85, lw=0)
ax.set_aspect("equal"); ax.grid(alpha=0.3)
ax.set_title("Section through the clips (blue rear, red front) over the plate outline")
ax.set_xlabel("lateral (mm)"); ax.set_ylabel("forward (mm)")

ax3 = fig.add_subplot(1, 2, 2, projection="3d")
for n, col in (("panel_rear", "#1f6feb"), ("panel_front", "#d1242f")):
    s = cq.importers.importStep(f"cad/out/{n}_in_place.step").val()
    vs, tris = s.tessellate(0.3, 0.3)
    V = np.array([[v.x, v.z, v.y] for v in vs])
    ax3.add_collection3d(Poly3DCollection(V[np.array(tris)], facecolors=col, edgecolors=col, linewidths=0.05, alpha=0.85, shade=True))
ax3.set_xlim(-90, 90); ax3.set_ylim(-90, 100); ax3.set_zlim(-60, 10)
ax3.set_box_aspect((180, 190, 70)); ax3.view_init(elev=22, azim=-125)
ax3.set_title("Panels in place (top plate hidden)")
fig.tight_layout(); fig.savefig("cad/out/panels_preview.png", dpi=110)
