"""FYP2 block diagram of the AI and mission software (sensors -> networks -> decision -> executors), with the
mission states underneath. Same style as fig_hw_arch.png. Writes docs/report/figures/fig_ai_software.png."""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                    # noqa: E402
from matplotlib.patches import FancyBboxPatch                      # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "figures" / "fig_ai_software.png"
NAVY, TEAL, GREY, ORANGE = "#1F3A5F", "#2E7D7A", "#5F6B7A", "#B3541E"
plt.rcParams["font.family"] = "DejaVu Sans"


def box(ax, x, y, w, h, title, lines, col, fs=11.5):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.008,rounding_size=0.015", fc="white", ec=col, lw=2))
    ax.add_patch(FancyBboxPatch((x, y + h - 0.07), w, 0.07, boxstyle="round,pad=0.008,rounding_size=0.015",
                                fc=col, ec=col, lw=2))
    ax.text(x + w / 2, y + h - 0.035, title, ha="center", va="center", color="white", fontsize=fs, weight="bold")
    for i, s in enumerate(lines):
        ax.text(x + w / 2, y + h - 0.115 - i * 0.048, s, ha="center", va="center", color="#222", fontsize=fs - 2)


def arrow(ax, a, b, col="#444"):
    ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", color=col, lw=1.8, shrinkA=2, shrinkB=2))


fig, ax = plt.subplots(figsize=(16, 8.2))
ax.set_xlim(0, 1.6)
ax.set_ylim(-0.03, 0.82)
ax.axis("off")

# column 1: sensors (hardware)
box(ax, 0.01, 0.56, 0.24, 0.20, "2 x Airy 3-D LiDAR", ["dome up + dome down", "point clouds"], ORANGE)
box(ax, 0.01, 0.31, 0.24, 0.20, "RGB camera", ["front, 96 deg", "images"], ORANGE)
box(ax, 0.01, 0.06, 0.24, 0.20, "Wheels + IMU", ["odometry", "(Pixhawk IMUs)"], ORANGE)
# column 2: AI on the Jetson
box(ax, 0.33, 0.56, 0.27, 0.20, "TravNet (U-Net)", ["8 x 8 m map, 10 cm cells", "free / crouch / blocked / drop"], TEAL)
box(ax, 0.33, 0.31, 0.27, 0.20, "PersonNet v4 (SSDLite)", ["survivor boxes", "+ LiDAR range"], TEAL)
box(ax, 0.33, 0.06, 0.27, 0.20, "Scan matching (Pi 5)", ["position without GNSS", "per-floor wall map"], NAVY)
# column 3: fusion
box(ax, 0.68, 0.43, 0.27, 0.22, "Survivor belief map", ["where could someone", "still be? (per floor)"], TEAL)
box(ax, 0.68, 0.12, 0.27, 0.22, "Slab opening finder", ["from the ceiling scan", "size >= 1.19 m"], TEAL)
# column 4: decision on the Pi 5
box(ax, 1.03, 0.52, 0.26, 0.24, "AI search", ["next best view", "verify from 2 viewpoints", "change floor, stop"], NAVY)
box(ax, 1.03, 0.10, 0.26, 0.30, "Mode rules (decide)", ["drive <= 5 cm", "crawl <= 12 cm", "crouch gap >= 0.473 m", "fly over / floor flight"], NAVY)
# column 5: executors
box(ax, 1.36, 0.47, 0.23, 0.22, "ESP32-S3", ["servos + wheels", "drive / crawl / crouch", "kneel and flip"], ORANGE)
box(ax, 1.36, 0.14, 0.23, 0.22, "Pixhawk 6X (PX4)", ["take-off, flight,", "landing"], ORANGE)

for y in (0.66, 0.41, 0.16):
    arrow(ax, (0.25, y), (0.33, y))
arrow(ax, (0.25, 0.62), (0.33, 0.20))                # LiDAR -> scan matching
arrow(ax, (0.60, 0.41), (0.68, 0.53))                # PersonNet -> belief
arrow(ax, (0.60, 0.16), (0.68, 0.48))                # map -> belief
arrow(ax, (0.60, 0.13), (0.68, 0.22))                # map -> opening
ax.plot([0.60, 0.99, 0.99], [0.735, 0.735, 0.30], color="#444", lw=1.8)   # TravNet -> rules, around
arrow(ax, (0.99, 0.30), (1.03, 0.30))
ax.text(0.80, 0.75, "drivable-ground map", fontsize=9.5, color=GREY, ha="center")
arrow(ax, (0.95, 0.54), (1.03, 0.64))                # belief -> search
arrow(ax, (0.95, 0.23), (1.03, 0.58))                # opening -> search
arrow(ax, (1.16, 0.52), (1.16, 0.40))                # search -> rules (goal)
arrow(ax, (1.29, 0.33), (1.36, 0.56))
arrow(ax, (1.29, 0.20), (1.36, 0.24))
ax.text(1.175, 0.455, "goal", fontsize=9.5, color=GREY)
ax.text(0.33, 0.795, "Jetson Nano: networks (propose)", fontsize=11, color=TEAL, weight="bold")
ax.text(1.03, 0.795, "Raspberry Pi 5: decides", fontsize=11, color=NAVY, weight="bold")
ax.text(1.36, 0.735, "execute, own failsafes", fontsize=10, color=ORANGE, weight="bold")

# mission states strip
states = ["ENTER", "LOOK", "GO", "VERIFY", "CONFIRM", "FLY OVER /\nFLOOR FLIGHT", "DONE\n(report)"]
x = 0.03
ax.text(0.01, 0.0, "Mission states:", fontsize=10.5, color=GREY, va="center", weight="bold")
x = 0.20
for i, s in enumerate(states):
    w = 0.17 if "\n" in s else 0.11
    ax.add_patch(FancyBboxPatch((x, -0.025), w, 0.05, boxstyle="round,pad=0.004,rounding_size=0.01",
                                fc="#EEF4F4", ec=TEAL, lw=1.2))
    ax.text(x + w / 2, 0.0, s, ha="center", va="center", fontsize=8.5 if "\n" in s else 9.5, color="#222")
    if i < len(states) - 1:
        arrow(ax, (x + w, 0.0), (x + w + 0.03, 0.0), col=GREY)
    x += w + 0.03
fig.savefig(OUT, dpi=150, bbox_inches="tight", facecolor="white")
print(OUT)
