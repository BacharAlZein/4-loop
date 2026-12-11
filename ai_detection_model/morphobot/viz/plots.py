"""Figures for the mission outputs (report-ready PNGs).

Colour rules (validated reference palette, dataviz skill):
  * magnitudes (elevation, clearance, step, roughness, traversability) use one
    sequential blue ramp, light = low; never-observed cells are neutral grey
  * locomotion modes are categorical in a fixed order -- drive blue, crouch
    orange, crawl aqua, fly violet -- always with a legend and direct labels
  * text stays in ink colours, never in series colours
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import BoundaryNorm, LinearSegmentedColormap, ListedColormap
from matplotlib.patches import Patch

INK, INK2, MUTED = "#0b0b0b", "#52514e", "#8a8984"
SURFACE, UNOBSERVED = "#fcfcfb", "#dcdbd6"
BLUE_RAMP = ["#cde2fb", "#9ec5f4", "#6da7ec", "#3987e5", "#256abf", "#184f95", "#0d366b"]
MODE_COLORS = {"drive": "#2a78d6", "crouch": "#eb6834", "crawl": "#1baf7a", "fly": "#6250d6",
               "blocked": "#3d3d3a", "unknown": UNOBSERVED}
MODE_ORDER = ["unknown", "drive", "crouch", "crawl", "fly", "blocked"]   # = MODE_* codes 0..5
STATE_MODE = {"drive": "drive", "crouch": "crouch", "crawl": "crawl", "fly": "fly", "wheelie": "crouch"}

SEQ = LinearSegmentedColormap.from_list("seq_blue", BLUE_RAMP)
SEQ.set_bad(UNOBSERVED)

plt.rcParams.update({
    "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
    "axes.edgecolor": "#c9c8c2", "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "axes.titlecolor": INK, "axes.titlesize": 11, "axes.titleweight": "bold", "font.size": 9,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
})

XLIM = (-10.5, 5.0)
YLIM = (-1.6, 1.6)


def _imshow(ax, layer, L, cmap, vmin=None, vmax=None, label=""):
    im = ax.imshow(np.ma.masked_invalid(layer).T, origin="lower", extent=L.extent, cmap=cmap,
                   vmin=vmin, vmax=vmax, interpolation="nearest", aspect="equal")
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)
    cb = plt.colorbar(im, ax=ax, fraction=0.015, pad=0.01)
    cb.set_label(label, color=INK2)
    cb.outline.set_visible(False)
    return im


def _blank_colorbar(ax):
    """Reserve the same colourbar slot as the other panels so all maps align."""
    sm = matplotlib.cm.ScalarMappable(cmap=SEQ)
    cb = plt.colorbar(sm, ax=ax, fraction=0.015, pad=0.01)
    cb.ax.set_visible(False)


def _mode_cmap():
    cmap = ListedColormap([MODE_COLORS[m] for m in MODE_ORDER])
    return cmap, BoundaryNorm(np.arange(-0.5, 6.5, 1), cmap.N)


def _path_overlay(ax, plan, level, label_modes=True):
    if plan is None or not plan.found:
        return
    pts = [p for p in plan.points if p[3] == level]
    if not pts:
        return
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    ax.plot(xs, ys, color=SURFACE, lw=4.2, solid_capstyle="round", zorder=4)
    ax.plot(xs, ys, color=INK, lw=1.8, solid_capstyle="round", zorder=5)
    if label_modes:
        prev = None
        for p in pts:
            if p[4] != prev:
                ax.annotate(p[4].upper(), (p[0], p[1]), xytext=(0, 9), textcoords="offset points",
                            fontsize=8, color=INK, ha="center", zorder=6,
                            bbox=dict(boxstyle="round,pad=0.15", fc=SURFACE, ec="none", alpha=0.85))
                ax.plot(p[0], p[1], "o", ms=5, color=MODE_COLORS[p[4]], mec=SURFACE, mew=1.5, zorder=6)
            prev = p[4]


def heatmaps(mlm, plan, out, cfg):
    for L in mlm.levels:
        fig, axes = plt.subplots(6, 1, figsize=(13, 15.5), constrained_layout=True)
        base = L.base
        _imshow(axes[0], L.elevation - base, L, SEQ, 0, 0.3, "m above floor")
        axes[0].set_title(f"Level {L.level} · elevation (multi-level surface map, inpainted holes ≤ 15 cm)")
        _imshow(axes[1], np.clip(L.clearance, 0, 3), L, SEQ.reversed(), 0, 1.5, "m (capped)")
        axes[1].set_title(f"Overhead clearance — darker = lower; drive needs ≥ {cfg.robot.height_drive + cfg.decision.height_margin:.3f} m, "
                          f"crouch ≥ {cfg.robot.height_crouch + cfg.decision.height_margin:.3f} m")
        _imshow(axes[2], L.step, L, SEQ, 0, 0.2, "m")
        axes[2].set_title(f"Step height inside the wheel footprint — drive ≤ {cfg.decision.step_max:.2f} m, "
                          f"crawl ≤ {cfg.decision.crawl_max:.2f} m")
        _imshow(axes[3], L.roughness, L, SEQ, 0, 0.05, "m (std)")
        axes[3].set_title("Roughness (std of elevation, 25 cm window)")
        _imshow(axes[4], np.where(np.isnan(L.elevation), np.nan, L.traversability), L, SEQ, 0, 1, "0 = untraversable")
        axes[4].set_title("Traversability (ETH-style: 1 − Σ wᵢ·xᵢ / xᵢ,crit, for driving)")
        cmap, norm = _mode_cmap()
        axes[5].imshow(L.mode_map.T, origin="lower", extent=L.extent, cmap=cmap, norm=norm,
                       interpolation="nearest", aspect="equal")
        if L.open_up.any():
            axes[5].contour(L.open_up.T.astype(float), levels=[0.5], extent=L.extent, colors=[INK], linewidths=1.2,
                            linestyles="--")
        axes[5].set_xlim(*XLIM)
        axes[5].set_ylim(*YLIM)
        _path_overlay(axes[5], plan, L.level)
        axes[5].set_title("Cheapest feasible mode per cell + planned path (dashed outline = opening to the floor above)")
        _blank_colorbar(axes[5])
        handles = [Patch(color=MODE_COLORS[m], label={"fly": "fly only"}.get(m, m)) for m in MODE_ORDER]
        fig.legend(handles=handles, ncol=6, loc="outside lower center", fontsize=9)
        for ax in axes:
            ax.set_ylabel("y [m]")
        axes[-1].set_xlabel("x [m]  (street → doorway → corridor → debris)")
        fig.savefig(out / f"heatmaps_level{L.level}.png", dpi=140)
        plt.close(fig)


def section(vm, rows, out, cfg, y_band=0.10):
    occ, free = vm.occupied(), vm.free()
    j0 = int((-y_band - vm.lo[1]) / vm.vs)
    j1 = int((y_band - vm.lo[1]) / vm.vs)
    o = occ[:, j0:j1 + 1, :].any(1)
    f = free[:, j0:j1 + 1, :].any(1) & ~o
    img = np.full(o.shape, 0.0)
    img[f] = 1.0
    img[o] = 2.0
    cmap = ListedColormap(["#ffffff", "#e3edf9", "#3d3d3a"])
    ext = [vm.lo[0], vm.lo[0] + o.shape[0] * vm.vs, vm.lo[2], vm.lo[2] + o.shape[1] * vm.vs]
    fig, ax = plt.subplots(figsize=(14, 5.2), constrained_layout=True)
    ax.imshow(img.T, origin="lower", extent=ext, cmap=cmap, vmin=0, vmax=2, interpolation="nearest", aspect="equal")
    tx = np.array([r["true_x"] for r in rows])
    tz = np.array([r["true_z"] for r in rows])
    modes = [r["robot_mode"] for r in rows]
    for m in ("drive", "crouch", "crawl", "fly", "wheelie"):
        mask = np.array([mm == m for mm in modes])
        if mask.any():
            ax.scatter(tx[mask], tz[mask], s=6, color=MODE_COLORS[STATE_MODE[m]], zorder=4,
                       label=f"{m} (robot base_link)")
    ex = np.array([r["est_x"] for r in rows]) if "est_x" in rows[0] else np.array([r["pose"][0] for r in rows])
    ez = np.array([r["est_z"] for r in rows]) if "est_z" in rows[0] else np.array([r["pose"][3] for r in rows])
    ax.plot(ex, ez, color=INK, lw=0.8, ls=":", zorder=5, label="estimated pose")
    for x, z, txt in ((-4.9, 0.95, "fallen beam\n(crouch under)"), (-2.8, 0.25, "blocks 8–12 cm\n(crawl)"),
                      (-1.1, 3.35, "opening\n(fly up)"), (1.0, 3.6, "floor 1\n(land)"), (2.7, 4.0, "wall + victim\n(scout)"),
                      (1.5, 1.3, "debris to ceiling")):
        ax.annotate(txt, (x, z), fontsize=8, color=INK, ha="center",
                    bbox=dict(boxstyle="round,pad=0.2", fc=SURFACE, ec="none", alpha=0.9))
    ax.set_xlim(*XLIM)
    ax.set_ylim(-0.2, 6.2)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("z [m]")
    ax.set_title("3-D map built from the two 2-D LiDARs — vertical section through the corridor centre (|y| ≤ 10 cm)")
    handles, labels = ax.get_legend_handles_labels()
    handles += [Patch(color="#3d3d3a", label="occupied voxel"), Patch(color="#e3edf9", label="observed free"),
                Patch(facecolor="#ffffff", edgecolor="#c9c8c2", label="never observed")]
    ax.legend(handles=handles, loc="upper left", ncol=3, fontsize=8)
    fig.savefig(out / "map_section.png", dpi=140)
    plt.close(fig)


def cloud3d(occ_pts, plan, rows, out, max_pts=60000):
    pts = occ_pts
    m = (pts[:, 0] > XLIM[0]) & (pts[:, 0] < XLIM[1]) & (np.abs(pts[:, 1]) < 1.8) & (pts[:, 2] < 6.1)
    pts = pts[m]
    if len(pts) > max_pts:
        pts = pts[np.random.default_rng(0).choice(len(pts), max_pts, replace=False)]
    fig = plt.figure(figsize=(14, 6.5))
    ax = fig.add_axes([0.0, 0.0, 0.92, 0.95], projection="3d")
    sc = ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], cmap=SEQ, s=0.6, alpha=0.6, vmin=0, vmax=6)
    ax.plot([r["true_x"] for r in rows], [r["true_y"] for r in rows], [r["true_z"] for r in rows],
            color="#eb6834", lw=2.4, label="robot trajectory")
    if plan is not None and plan.found:
        ax.plot([p[0] for p in plan.points], [p[1] for p in plan.points], [p[2] for p in plan.points],
                color=INK, lw=1.4, ls="--", label="planned path (final map)")
    ax.set_box_aspect((15.5, 3.6, 6.2), zoom=1.25)
    ax.view_init(elev=24, azim=-62)
    ax.set_yticks([-1.5, 0, 1.5])
    ax.set_zticks([0, 2, 4, 6])
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]", labelpad=-4)
    ax.set_zlabel("z [m]")
    ax.set_title("Reconstructed 3-D environment (occupied voxels, coloured by height)", pad=0)
    cax = fig.add_axes([0.92, 0.25, 0.012, 0.5])
    cb = fig.colorbar(sc, cax=cax)
    cb.set_label("height z [m]", color=INK2)
    cb.outline.set_visible(False)
    ax.legend(loc="upper left", bbox_to_anchor=(0.05, 0.92))
    fig.savefig(out / "map_3d.png", dpi=140, bbox_inches="tight", pad_inches=0.15)
    plt.close(fig)


def plan_view(mlm, plan, out, cfg):
    fig, axes = plt.subplots(2, 1, figsize=(13, 6.8), constrained_layout=True)
    cmap, norm = _mode_cmap()
    for ax, L in zip(axes[::-1], mlm.levels):
        ax.imshow(L.mode_map.T, origin="lower", extent=L.extent, cmap=cmap, norm=norm, interpolation="nearest")
        if L.open_up.any():
            ax.contour(L.open_up.T.astype(float), levels=[0.5], extent=L.extent, colors=[INK], linewidths=1.2,
                       linestyles="--")
        _path_overlay(ax, plan, L.level)
        ax.set_xlim(*XLIM)
        ax.set_ylim(*YLIM)
        ax.set_ylabel("y [m]")
        ax.set_title(f"Level {L.level} (floor at z = {L.base:.1f} m)")
    axes[-1].set_xlabel("x [m]")
    handles = [Patch(color=MODE_COLORS[m], label={"fly": "fly only"}.get(m, m)) for m in MODE_ORDER]
    fig.legend(handles=handles, ncol=6, loc="outside lower center", fontsize=9)
    if plan is not None and plan.found:
        txt = "   →   ".join(f"{s.mode.upper()} {s.length_m:.1f} m" for s in plan.segments)
        fig.suptitle(f"Multi-modal plan, start → floor-1 goal: {plan.energy_j / 1000:.1f} kJ "
                     f"({plan.energy_j / 3600:.1f} Wh), {plan.time_s:.0f} s\n{txt}", fontsize=10, color=INK)
    fig.savefig(out / "plan.png", dpi=140)
    plt.close(fig)


def timeline(rows, events, cfg, out):
    t = np.array([r["t"] for r in rows])
    fig, axes = plt.subplots(5, 1, figsize=(13, 11), sharex=True, constrained_layout=True,
                             gridspec_kw={"height_ratios": [1.3, 1, 1, 0.5, 1]})
    st = np.array([r["stage"] for r in rows])
    axes[0].step(t, st, where="post", color="#2a78d6", lw=2)
    from morphobot.decision.mission import STAGE_LABELS
    axes[0].set_yticks(range(12), [f"{i} {s}" for i, s in enumerate(STAGE_LABELS)], fontsize=7)
    axes[0].set_title("Mission stage (same 12 stages as the HTML sim)")
    axes[0].grid(axis="y", alpha=0.25)

    pr = np.array([np.nan if r["p_imp_raw"] in (None, "") else float(r["p_imp_raw"]) for r in rows])
    pg = np.array([np.nan if r["p_imp"] in (None, "") else float(r["p_imp"]) for r in rows])
    axes[1].plot(t, pr, color="#9ec5f4", lw=1.2, label="P(impassable) per frame")
    axes[1].plot(t, pg, color="#2a78d6", lw=2, label="after temporal gate (EMA + 4-frame confirm)")
    axes[1].axhline(cfg.decision.impassable_gate, color=INK2, lw=1, ls="--")
    axes[1].text(t[-1], cfg.decision.impassable_gate + 0.02, "gate 85 %", ha="right", color=INK2, fontsize=8)
    axes[1].set_ylim(0, 1.02)
    axes[1].legend(loc="upper left", fontsize=8)
    axes[1].set_title("TerrainNet (MobileNetV2) — gaps = net paused (in flight / transforming)")

    qr = np.array([float(r["p_person_raw"]) for r in rows])
    qg = np.array([float(r["p_person"]) if r["p_person"] not in (None, "") else np.nan for r in rows])
    axes[2].plot(t, qr, color="#f7b99f", lw=1.2, label="P(person) per frame")
    axes[2].plot(t, qg, color="#eb6834", lw=2, label="after temporal gate")
    axes[2].axhline(cfg.decision.person_gate, color=INK2, lw=1, ls="--")
    axes[2].text(t[-1], cfg.decision.person_gate + 0.02, "gate 80 %", ha="right", color=INK2, fontsize=8)
    axes[2].set_ylim(0, 1.02)
    axes[2].legend(loc="upper left", fontsize=8)
    axes[2].set_title("Person detector")

    modes = [STATE_MODE.get(r["robot_mode"], "drive") for r in rows]
    for i in range(len(t) - 1):
        axes[3].axvspan(t[i], t[i + 1], color=MODE_COLORS[modes[i]], lw=0)
    axes[3].set_yticks([])
    axes[3].set_title("Locomotion mode (wheelie shown with crouch colour; see legend)")
    axes[3].legend(handles=[Patch(color=MODE_COLORS[m], label=m) for m in ("drive", "crouch", "crawl", "fly")],
                   ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.25), fontsize=8)

    axes[4].plot(t, [r["true_z"] for r in rows], color="#2a78d6", lw=2, label="true base_link height")
    axes[4].plot(t, [r["est_z"] if "est_z" in r else r["pose"][3] for r in rows], color=INK, lw=1, ls=":",
                 label="estimated (LiDAR altimeters + baro)")
    axes[4].set_ylabel("z [m]")
    axes[4].legend(loc="upper left", fontsize=8)
    axes[4].set_title(f"Height — battery used by the end: {rows[-1]['battery_wh']:.1f} Wh "
                      f"({100 * rows[-1]['battery_wh'] / cfg.planning.battery_wh:.1f} %)")
    axes[4].set_xlabel("mission time [s]")
    for (te, a, b, msg) in events:
        if b in ("crouch", "crawl", "lift", "land", "scout", "found"):
            for ax in axes:
                ax.axvline(te, color="#c9c8c2", lw=0.8, zorder=0)
    fig.savefig(out / "timeline.png", dpi=140)
    plt.close(fig)


def localisation(rows, out):
    t = np.array([r["t"] for r in rows])
    ex = np.array([r["est_x"] if "est_x" in r else r["pose"][0] for r in rows])
    ey = np.array([r["est_y"] if "est_y" in r else r["pose"][1] for r in rows])
    tx = np.array([r["true_x"] for r in rows])
    ty = np.array([r["true_y"] for r in rows])
    fig, axes = plt.subplots(2, 1, figsize=(12, 6), constrained_layout=True)
    axes[0].plot(tx, ty, color="#2a78d6", lw=2.2, label="ground truth")
    axes[0].plot(ex, ey, color=INK, lw=1, ls=":", label="EKF estimate (odometry + ICP + GNSS outdoors)")
    axes[0].set_xlabel("x [m]")
    axes[0].set_ylabel("y [m]")
    axes[0].set_title("Trajectory (top view)")
    axes[0].legend(fontsize=8)
    err = np.hypot(ex - tx, ey - ty)
    axes[1].plot(t, err, color="#2a78d6", lw=1.8)
    axes[1].set_ylabel("|xy error| [m]")
    axes[1].set_xlabel("mission time [s]")
    axes[1].set_title(f"Planar localisation error — RMSE {np.sqrt((err ** 2).mean()):.3f} m, max {err.max():.3f} m")
    axes[1].grid(alpha=0.25)
    fig.savefig(out / "localisation.png", dpi=140)
    plt.close(fig)
