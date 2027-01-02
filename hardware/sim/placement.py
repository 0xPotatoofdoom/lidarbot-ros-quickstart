"""Quasi-static placement study for mounting a handheld vacuum on the Yahboom MicroROS V2.

Geometry comes from Yahboom's STEP (cad/yahboom/microros_v2_ptz.step, indexed by
inspect_step.py). STEP axes: x = lateral, y = up, z = forward (+z front). Here we use
h = height above the floor (y + 72.3) and z = forward. Units: mm, g.

Rover support: two drive wheels near the FRONT (axle z=58, h=36) and a single ball caster
at the REAR (z=-66.5). Nothing supports the nose, so weight ahead of the axle unloads the
caster; if the combined CoM passes the axle the rover tips forward.

Everything marked EST is an estimate to replace with measurements. Run:
    .venv/bin/python sim/placement.py
Outputs sim/out/placement_results.md and sim/out/placement_side_views.png.
"""
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "sim" / "out"
FLOOR_Y = -72.3                     # lowest wheel point in the STEP
G = 9.81

# --- Rover geometry (from STEP) ------------------------------------------------------
AXLE_Z, AXLE_H = 58.0, 36.0
CASTER_Z = -66.5
TOP_PLATE_FRONT_Z = 101.5           # top plate y=-2..0  -> h 70.3..72.3
BOTTOM_PLATE_FRONT_Z = 97.5         # bottom plate y=-50..-47 -> h 22.3..25.3
HALF_WIDTH_PLATE = 86.0
LIDAR_SCAN_H = 157.0                # EST: optical window of the T-mini Plus (body h 147..166)
LIDAR_Z = -28.0
CAMERA = dict(z=86.0, h=128.0)      # EST: PTZ camera lens (camera board at z 72..85, h 91..131)

# --- Rover mass model (EST positions; scaled to the weighed total below) -------------------------
ROVER_MASSES = [  # (name, grams, z, h)
    ("wheels+tyres", 70, AXLE_Z, AXLE_H),
    ("motors+gearboxes", 190, 58.0, 43.0),
    ("battery 3S 2200mAh", 165, -15.0, 58.0),
    ("top plate", 140, 7.0, 71.3),
    ("bottom plate", 100, 5.0, 23.8),
    ("lidar", 75, LIDAR_Z, 156.0),
    ("lidar tower + boards", 60, -38.0, 120.0),
    ("ESP32 control board", 30, -20.0, 85.0),
    ("PTZ camera + servos", 70, 50.0, 115.0),
    ("caster", 15, CASTER_Z, 10.0),
    ("standoffs, screws, wiring", 145, 7.0, 50.0),
]
# Weighed by user: 1130 g total. Where the extra ~70 g (Orange Pi, cabling?) sits is unknown,
# so scale every item proportionally; positions (and so the CoM estimate) stay EST.
ROVER_TOTAL_G = 1130.0
_scale = ROVER_TOTAL_G / sum(m for _, m, _, _ in ROVER_MASSES)
ROVER_MASSES = [(n, m * _scale, z, h) for n, m, z, h in ROVER_MASSES]

# --- Vacuum (EST until measured) -------------------------------------------------------
VAC_LEN = 140.0                     # user: ~56 x 140 mm tube
VAC_DIA = 56.0
VAC_MASS = 156.0                    # weighed by user
VAC_COM_FROM_NOZZLE = 0.62          # fraction of length; motor+battery sit in the black rear body
NOZZLE_GAP = 5.0                    # nozzle tip height above the floor

BRAKE_TYPICAL_G = 0.3
BRAKE_ESTOP_G = 0.5


@dataclass
class Config:
    name: str
    note: str
    # vacuum body as a cylinder: start point (nozzle end) and unit direction toward the tail, in (z, h, x)
    p0: tuple
    direction: tuple
    extra_mass: list = field(default_factory=list)   # printed parts: (name, g, z, h)
    crosswise: bool = False


def vac_axis(cfg):
    p0 = np.array(cfg.p0, float)
    d = np.array(cfg.direction, float)
    d /= np.linalg.norm(d)
    return p0, d


def combined_com(cfg):
    p0, d = vac_axis(cfg)
    vc = p0 + d * VAC_LEN * VAC_COM_FROM_NOZZLE
    items = [(m, z, h) for _, m, z, h in ROVER_MASSES]
    items.append((VAC_MASS, vc[0], vc[1]))
    items += [(m, z, h) for _, m, z, h in cfg.extra_mass]
    M = sum(i[0] for i in items)
    z = sum(i[0] * i[1] for i in items) / M
    h = sum(i[0] * i[2] for i in items) / M
    return M, z, h, vc


def rover_only_com():
    M = sum(m for _, m, _, _ in ROVER_MASSES)
    z = sum(m * zz for _, m, zz, _ in ROVER_MASSES) / M
    h = sum(m * hh for _, m, _, hh in ROVER_MASSES) / M
    return M, z, h


def caster_fraction(z):
    return (AXLE_Z - z) / (AXLE_Z - CASTER_Z)


def tip_decel_g(z, h):
    """Forward braking decel (in g) at which the caster unloads and the nose drops."""
    return (AXLE_Z - z) / h


def sample_points(cfg, n_len=40, n_ring=12):
    p0, d = vac_axis(cfg)
    a = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(d, a); e1 /= np.linalg.norm(e1)
    e2 = np.cross(d, e1)
    pts = []
    for t in np.linspace(0, VAC_LEN, n_len):
        c = p0 + d * t
        for k in range(n_ring):
            ang = 2 * math.pi * k / n_ring
            pts.append(c + (VAC_DIA / 2) * (math.cos(ang) * e1 + math.sin(ang) * e2))
    return np.array(pts)  # columns: z, h, x


def load_shells():
    p = json.loads((ROOT / "cad/yahboom/microros_v2_ptz.parts.json").read_text())
    boxes = []
    for q in p:
        x0, y0, z0, x1, y1, z1 = q["bbox"]
        if q["area"] < 150:
            continue
        boxes.append((z0, y0 - FLOOR_Y, x0, z1, y1 - FLOOR_Y, x1))
    return boxes


def collisions(cfg, boxes, margin=2.0):
    pts = sample_points(cfg)
    hits = 0
    for z0, h0, x0, z1, h1, x1 in boxes:
        inside = ((pts[:, 0] > z0 - margin) & (pts[:, 0] < z1 + margin) &
                  (pts[:, 1] > h0 - margin) & (pts[:, 1] < h1 + margin) &
                  (pts[:, 2] > x0 - margin) & (pts[:, 2] < x1 + margin))
        hits += int(inside.any())
    floor_hit = bool((pts[:, 1] < 1.0).any())
    return hits, floor_hit


def lidar_occlusion_deg(cfg):
    pts = sample_points(cfg)
    above = pts[pts[:, 1] > LIDAR_SCAN_H - 5]
    if len(above) == 0:
        return 0.0
    angs = np.degrees(np.arctan2(above[:, 2], above[:, 0] - LIDAR_Z))
    return float(angs.max() - angs.min())


def camera_blocks(cfg):
    """Fraction of the camera's forward/down view cone (0..-35 deg pitch, +-25 deg yaw) hit by the vacuum."""
    pts = sample_points(cfg, 60, 16)
    dz = pts[:, 0] - CAMERA["z"]
    dh = pts[:, 1] - CAMERA["h"]
    ahead = dz > 5
    pitch = np.degrees(np.arctan2(dh[ahead], dz[ahead]))
    yaw = np.degrees(np.arctan2(pts[ahead, 2], dz[ahead]))
    in_cone = (pitch < 0) & (pitch > -35) & (np.abs(yaw) < 25)
    if not in_cone.any():
        return 0.0
    # coverage of the pitch band
    band = np.unique(np.round(pitch[in_cone]))
    return min(1.0, len(band) / 35.0)


def swept_radius(cfg):
    """Radius swept when spinning on the spot (about the axle midpoint)."""
    pts = sample_points(cfg)
    r_vac = float(np.max(np.hypot(pts[:, 0] - AXLE_Z, pts[:, 2])))
    r_rover = math.hypot(-87.2 - AXLE_Z, HALF_WIDTH_PLATE)
    return r_vac, r_rover


def nozzle_drop_on_bump(cfg, bump=5.0):
    """Nozzle drop when the rear caster rides over a bump of `bump` mm (rover pivots on the axle)."""
    nz = cfg.p0[0]
    return bump * (nz - AXLE_Z) / (AXLE_Z - CASTER_Z)


def configs():
    r = VAC_DIA / 2
    cfgs = []
    for ang in (90, 70, 55):
        a = math.radians(ang)
        # nozzle tip just ahead of the bottom plate, tail leaning back over the robot
        tip_z = BOTTOM_PLATE_FRONT_Z + r * math.sin(a) + 6 + (0 if ang == 90 else 0)
        cfgs.append(Config(
            name=f"Upright {ang}°",
            note=f"nozzle down at the front, body leaning back {90 - ang}° from vertical",
            p0=(tip_z, NOZZLE_GAP, 0.0),
            direction=(-math.cos(a), math.sin(a), 0.0),
            extra_mass=[("cradle", 45, tip_z - 20, 60)]))
    cfgs.append(Config(
        name="Crosswise + floor head",
        note="vacuum lying across the front bumper, printed elbow + 150 mm slot floor head",
        p0=(TOP_PLATE_FRONT_Z + r + 6, 52.0, -VAC_LEN / 2),
        direction=(0, 0, 1.0),
        extra_mass=[("cradle + elbow + floor head", 70, TOP_PLATE_FRONT_Z + 25, 25)],
        crosswise=True))
    cfgs.append(Config(
        name="Lengthwise on top + duct",
        note="vacuum lying on the top plate under the lidar tower, nozzle forward into a printed duct down the front",
        p0=(TOP_PLATE_FRONT_Z + 10, 72.3 + r + 2, 0.0),
        direction=(-1.0, 0, 0),
        extra_mass=[("cradle + duct + floor head", 75, TOP_PLATE_FRONT_Z + 15, 30)]))
    return cfgs


def side_view(ax, boxes, cfg, com):
    for z0, h0, x0, z1, h1, x1 in boxes:
        ax.add_patch(plt.Rectangle((z0, h0), z1 - z0, h1 - h0, fc="#9aa4ad", ec="none", alpha=0.08))
    pts = sample_points(cfg, 40, 24)
    ax.scatter(pts[:, 0], pts[:, 1], s=2, c="#1f6feb", alpha=0.5)
    ax.axhline(0, c="k", lw=1)
    ax.plot([AXLE_Z], [AXLE_H], "ko", ms=5)
    ax.plot([CASTER_Z], [6.5], "ks", ms=5)
    ax.plot([com[0]], [com[1]], marker="X", c="#d1242f", ms=11)
    ax.axvline(AXLE_Z, c="#d1242f", ls=":", lw=1)
    ax.axhline(LIDAR_SCAN_H, c="#8250df", ls="--", lw=0.8)
    ax.set_xlim(-120, 260); ax.set_ylim(-10, 230); ax.set_aspect("equal")
    ax.set_title(cfg.name, fontsize=10)
    ax.set_xlabel("forward (mm)")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    boxes = load_shells()
    M0, z0, h0 = rover_only_com()
    rows = []
    cfgs = configs()
    fig, axes = plt.subplots(1, len(cfgs), figsize=(4.2 * len(cfgs), 3.6), sharey=True)
    for ax, cfg in zip(axes, cfgs):
        M, z, h, vc = combined_com(cfg)
        hits, floor_hit = collisions(cfg, boxes)
        r_vac, r_rov = swept_radius(cfg)
        rows.append(dict(
            name=cfg.name, note=cfg.note,
            com_ahead=z - AXLE_Z, com_h=h,
            caster=caster_fraction(z), tip=tip_decel_g(z, h),
            hits=hits, floor=floor_hit,
            lidar=lidar_occlusion_deg(cfg), cam=camera_blocks(cfg),
            swept=max(0.0, r_vac - r_rov), drop=nozzle_drop_on_bump(cfg)))
        side_view(ax, boxes, cfg, (z, h))
    axes[0].set_ylabel("height (mm)")
    fig.tight_layout()
    fig.savefig(OUT / "placement_side_views.png", dpi=130)

    lines = [
        "# Vacuum placement study (first pass, estimated vacuum)",
        "",
        f"Rover alone (EST mass model): {M0:.0f} g, CoM {AXLE_Z - z0:.0f} mm behind the axle, "
        f"{h0:.0f} mm high -> caster carries {caster_fraction(z0):.0%}, tips forward at {tip_decel_g(z0, h0):.2f} g braking.",
        f"Vacuum EST: {VAC_LEN:.0f} mm x Ø{VAC_DIA:.0f} mm, {VAC_MASS:.0f} g, CoM {VAC_COM_FROM_NOZZLE:.0%} from the nozzle.",
        "",
        "| Placement | CoM vs axle | Caster load | Tips at braking | Collisions | Lidar blocked | Camera view blocked | Extra swept radius | Nozzle drop, 5 mm bump at caster |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        com = f"{-r['com_ahead']:.0f} mm behind" if r["com_ahead"] < 0 else f"**{r['com_ahead']:.0f} mm AHEAD**"
        tip = f"{r['tip']:.2f} g" if r["tip"] > 0 else "**tips at rest**"
        lines.append(
            f"| {r['name']} | {com} | {r['caster']:.0%} | {tip} | {r['hits']}{' + floor' if r['floor'] else ''} | "
            f"{r['lidar']:.0f}° | {r['cam']:.0%} | {r['swept']:.0f} mm | {r['drop']:.1f} mm |")
    lines += ["", f"Braking reference: typical stop ≈ {BRAKE_TYPICAL_G} g, hard e-stop ≈ {BRAKE_ESTOP_G} g. "
              "A placement should tip only above the e-stop value, and keep the caster loaded (≥ 15 %) for steering.", ""]
    for r in rows:
        lines.append(f"- **{r['name']}**: {r['note']}.")
    (OUT / "placement_results.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
