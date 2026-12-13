"""Side view of the sensing geometry used in the Gazebo AI simulation (sim_gz/models/morphobot_airy_demo/model.sdf),
with the measured v1.6 drive envelope for comparison. All numbers are read from the model / measured meshes."""
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Wedge

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / "docs" / "report" / "figures" / "sensor_coverage.png"
dims = json.loads((ROOT / "outputs" / "search" / "v16_mode_dims.json").read_text())

BASE_Z = 0.30                      # body centre above the floor (gz_mission BASE_Z)
TOP_Z, BOT_Z = BASE_Z + 0.1065, BASE_Z - 0.1065
RINGS = 32                         # vertical beams per dome, 0..90 deg
CAM = (0.21, BASE_Z + 0.02)        # camera mount (x, z)
PITCH = 0.1187                     # rad down
HFOV, W, H = 1.68, 640, 360
VFOV = 2 * math.atan(math.tan(HFOV / 2) * H / W)

fig, ax = plt.subplots(figsize=(11, 5.2), dpi=160)
ax.set_aspect("equal")
X0, X1, Z1 = -1.6, 2.4, 1.35
ax.set_xlim(X0, X1)
ax.set_ylim(-0.05, Z1)
ax.axhline(0, color="#444", lw=1.2, zorder=7)
ax.fill_between([X0, X1], -0.05, 0, color="#ddd", zorder=6)

# blind band between the two domes (no ring samples it at any range)
ax.add_patch(Rectangle((X0, BOT_Z), X1 - X0, TOP_Z - BOT_Z, color="#e8a33d", alpha=0.18, lw=0))
ax.text(X1 - 0.02, (TOP_Z + BOT_Z) / 2, f"blind band {BOT_Z:.2f}–{TOP_Z:.2f} m\n(neither dome samples it)",
        ha="right", va="center", fontsize=8, color="#a0611a")

# Airy rings (side plane), upper dome up, lower dome down
for k in range(RINGS):
    th = math.radians(90 * k / (RINGS - 1))
    for sgn, z0, col in ((1, TOP_Z, "#2f6fb2"), (-1, BOT_Z, "#2e9a5b")):
        for dirx in (1, -1):
            dx, dz = dirx * math.cos(th), sgn * math.sin(th)
            t = 3.0
            if sgn < 0 and dz < 0:
                t = min(t, z0 / -dz)                     # hits the floor
            ax.plot([dirx * 0.03, dirx * 0.03 + dx * t], [z0, z0 + dz * t], color=col, lw=0.45, alpha=0.55)
            if sgn < 0 and dz < 0 and abs(dx * t) < 2.4:
                ax.plot(dirx * 0.03 + dx * t, 0, "o", ms=1.6, color=col)

# Gazebo AI robot (box body, wheels r 0.20 at x +-0.28, z 0.20)
ax.add_patch(Rectangle((-0.20, BASE_Z - 0.075), 0.40, 0.15, fc="#b9c2cc", ec="#333", lw=1, zorder=3))
for x in (-0.28, 0.28):
    ax.add_patch(Circle((x, 0.20), 0.20, fc="none", ec="#333", lw=1, ls="-", zorder=3))
for z0, col, lab in ((TOP_Z, "#2f6fb2", "upper Airy"), (BOT_Z, "#2e9a5b", "lower Airy (inverted)")):
    ax.add_patch(Rectangle((-0.03, z0 - 0.025), 0.06, 0.05, fc=col, ec="k", lw=0.6, zorder=4))
ax.annotate(f"upper Airy  z = {TOP_Z:.4f} m\n360° × 90° up, {RINGS} rings (2.9°)\nrange 0.10–30 m",
            (0.0, TOP_Z + 0.03), (-1.55, 1.12), fontsize=8, color="#2f6fb2",
            arrowprops=dict(arrowstyle="-", color="#2f6fb2", lw=0.8))
def ring_gap(d):
    """Spacing of the lower dome's floor rings around distance d (m)."""
    step = math.radians(90 / (RINGS - 1))
    th = math.atan(BOT_Z / d)
    return BOT_Z / math.tan(th - step) - d


ax.annotate(f"lower Airy  z = {BOT_Z:.4f} m\n360° × 90° down (mounted inverted)\nfloor rings {ring_gap(0.2) * 100:.0f} cm "
            f"apart at 0.2 m, {ring_gap(1.0) * 100:.0f} cm at 1 m",
            (0.0, BOT_Z - 0.03), (-1.55, 0.62), fontsize=8, color="#2e9a5b",
            arrowprops=dict(arrowstyle="-", color="#2e9a5b", lw=0.8))

# camera cone
cx, cz = CAM
lo, hi = -PITCH - VFOV / 2, -PITCH + VFOV / 2
ax.add_patch(Wedge((cx, cz), 2.1, math.degrees(lo), math.degrees(hi), fc="#d24b4b", alpha=0.12, ec="#d24b4b", lw=0.8))
ax.plot([cx, cx + 2.1 * math.cos(-PITCH)], [cz, cz + 2.1 * math.sin(-PITCH)], color="#d24b4b", lw=0.8, ls="--")
near = cz / math.tan(-lo)
ax.plot(cx + near, 0, "v", color="#d24b4b", ms=6)
ax.text(cx + near + 0.03, 0.03, f"camera sees the floor from {near + cx:.2f} m", fontsize=8, color="#d24b4b")
ax.text(1.25, 0.98, f"RGB camera at x {cx:.2f}, z {cz:.2f} m\n{W} × {H}, {math.degrees(HFOV):.0f}° × "
        f"{math.degrees(VFOV):.1f}°, pitched {math.degrees(PITCH):.1f}° down", fontsize=8, color="#d24b4b")

# measured v1.6 drive envelope (meshes), for scale
dv = dims["drive"]
ax.add_patch(Rectangle((-dv["length"] / 2, 0), dv["length"], dv["height"], fc="none", ec="#7a3fa0", lw=1.2, ls=":",
                       zorder=5))
ax.text(-dv["length"] / 2, dv["height"] + 0.02,
        f"real v1.6, drive: {dv['length']:.2f} × {dv['width']:.2f} × {dv['height']:.3f} m, belly {dv['body_clearance']:.3f} m",
        fontsize=8, color="#7a3fa0")
ax.set_xlabel("x forward (m)")
ax.set_ylabel("z above the floor (m)")
ax.set_title("Sensing geometry of the simulated robot (side plane) with the measured v1.6 drive envelope", fontsize=10)
ax.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(OUT)
print(OUT, "VFOV deg", math.degrees(VFOV), "near", near + cx)
