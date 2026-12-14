"""Clean renders of OUR robot (morphobot v1.6, arm-wheel L = 235 mm) for the slides, from the 70 exported meshes.

Same geometry and joint angles as the Gazebo executor (sim_gz/ai/v16.py NODES), so the pictures match the robot that
the simulation checks against every wall. Plain white background, flat shading, no axes.

    python docs/report/tools/fig_design_render.py

Writes docs/report/figures/design_hero.png (drive + flight) and design_modes_render.png (5 modes in a row).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim_gz" / "ai"))
import v16  # noqa: E402
from v16_physics import _read_stl  # noqa: E402

OUT = ROOT / "docs" / "report" / "figures"
LIGHT = np.array([0.35, -0.55, 0.85])
LIGHT /= np.linalg.norm(LIGHT)
ORANGE = "#B3541E"
NAVY = "#1F3A5F"


def pose(node):
    st = v16.State()
    st.node = node
    for i in range(4):
        st.j1[i], st.j2[i] = v16.NODES[node][1](i)
    st.thr = v16.HOVER if node == "air" else 0.0
    return st


_MESH = {}


def mesh(name):
    if name not in _MESH:
        _MESH[name] = _read_stl(v16.MODEL / "meshes" / name)
    return _MESH[name]


def triangles(st, alt=0.0):
    st.alt = alt
    mats = v16.part_mats(st, 0.0, 0.0, 0.0, 0.0)
    tris, cols = [], []
    for part, meshes in v16.META["parts"].items():
        M = mats[part]
        for m in meshes:
            t = mesh(m["mesh"])
            w = t @ M[:3, :3].T + M[:3, 3]
            n = np.cross(w[:, 1] - w[:, 0], w[:, 2] - w[:, 0])
            nn = np.linalg.norm(n, axis=1, keepdims=True)
            ok = nn[:, 0] > 1e-12
            n = n[ok] / nn[ok]
            shade = 0.45 + 0.55 * np.abs(n @ LIGHT)
            base = np.array(matplotlib.colors.to_rgb(m["color"]))
            tris.append(w[ok])
            cols.append(np.clip(base[None, :] * shade[:, None] + 0.04, 0, 1))
    discs = []
    if st.thr > 0.05:                                     # swept prop discs, translucent orange
        ang = np.linspace(0, 2 * math.pi, 64)
        r = v16.P["propR"]
        for lg in v16.LEGS:
            D = mats["disc_" + lg["name"]]
            ring = np.column_stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(ang), np.ones_like(ang)])
            discs.append((ring @ D.T)[:, :3])
    return np.concatenate(tris), np.concatenate(cols), discs


def draw(ax, node, title=None, sub=None, alt=0.0, elev=22, azim=-58, lim=0.62):
    tri, col, discs = triangles(pose(node), alt)
    pc = Poly3DCollection(tri, facecolors=col, edgecolors="none", linewidths=0)
    ax.add_collection3d(pc)
    for d in discs:
        ax.add_collection3d(Poly3DCollection([d], facecolors=(0.70, 0.33, 0.12, 0.22), edgecolors=ORANGE,
                                             linewidths=0.8))
    zc = tri[:, :, 2].mean()
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_zlim(zc - lim, zc + lim)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    if title:
        ax.set_title(title, fontsize=15, color=NAVY, fontweight="bold", pad=0, y=0.93)
    if sub:
        ax.text2D(0.5, 0.06, sub, transform=ax.transAxes, ha="center", fontsize=11, color="#5F6B7A")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    plt.rcParams["font.family"] = "DejaVu Sans"

    fig = plt.figure(figsize=(13, 5.6), dpi=180)
    a = fig.add_subplot(1, 2, 1, projection="3d")
    draw(a, "drive", "Drive", "0.83 × 0.32 m · wheels Ø400 mm · skid steer", lim=0.40)
    b = fig.add_subplot(1, 2, 2, projection="3d")
    draw(b, "air", "Fly", "1.08 m span · 4 × 14\" props inside the wheel rings", lim=0.48)
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0, wspace=0)
    fig.savefig(OUT / "design_hero.png", facecolor="white", bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)

    modes = [("drive", "Drive", "flat ground"), ("gait", "Crawl", "rubble ≤ 12 cm"),
             ("crouch", "Crouch", "low overhang"), ("kneel", "Kneel", "body on 4 feet"),
             ("flipped", "Flip", "arms turn, nothing touches"), ("air", "Fly", "quad X")]
    fig = plt.figure(figsize=(18, 3.6), dpi=170)
    for i, (n, t, s) in enumerate(modes):
        ax = fig.add_subplot(1, len(modes), i + 1, projection="3d")
        draw(ax, n, t, s, elev=20, azim=-60, lim=0.50)
    fig.subplots_adjust(left=0, right=1, top=1, bottom=0, wspace=-0.08)
    fig.savefig(OUT / "design_modes_render.png", facecolor="white", bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)
    print("wrote", OUT / "design_hero.png", OUT / "design_modes_render.png")


if __name__ == "__main__":
    main()
