"""Quick-print fit tests: a short, full-height slice of each panel round one standoff.

Each checks the 44.6 mm height between the plates and the snap of both clips (top and bottom)
on a real standoff. Cut from the same geometry as the full panels, so a good fit here means a
good fit there.
Usage: .venv/bin/python cad/test_pieces.py   -> cad/out/test_rear_clip.stl, test_front_clip.stl
"""
from pathlib import Path

import cadquery as cq

import side_panels as P

OUT = Path(__file__).resolve().parent / "out"
SLICE = 34.0   # mm of panel kept round the standoff


def main():
    rear, front, (y0, y1) = P.build()
    cuts = {
        # left rear standoff (-60, -43): its clip arm runs straight back to the wall
        "test_rear_clip": (rear, P.box(-60 - SLICE / 2, -60 + SLICE / 2, y0 - 1, y1 + 1, -100, -30)),
        # left front standoff (-31.5, 82)
        "test_front_clip": (front, P.box(-31.5 - SLICE / 2, -31.5 + SLICE / 2, y0 - 1, y1 + 1, 70, 110)),
    }
    for name, (panel, keep) in cuts.items():
        piece = panel.intersect(keep)
        solids = piece.Solids()
        piece = max(solids, key=lambda s: s.Volume())      # drop any stray slivers
        p = P.for_printing(piece, y0)
        P.export_stl(p, OUT / f"{name}.stl")
        bb = p.BoundingBox()
        print(f"{name}: {bb.xlen:.1f} x {bb.ylen:.1f} x {bb.zlen:.1f} mm, {piece.Volume() / 1000:.1f} cm³ "
              f"(~{piece.Volume() / 1000 * 1.27:.0f} g PETG), dropped {len(solids) - 1} slivers")


if __name__ == "__main__":
    main()
