"""Live mission dashboard and MP4 recorder for gz_mission.py (what the robot sees, and what the AI thinks).

One 1920x1080 frame, six panels:

    +----------------------+----------------------+----------------------+
    |                 header: building, mission clock, current decision                 |
    +----------------------+----------------------+----------------------+
    | 3-D follow view      | robot camera +       | the robot's own map  |
    | (Gazebo, demo world) | PersonNet detections | of this floor, path, |
    |                      | (gate, distance)     | candidates/confirmed |
    +----------------------+----------------------+----------------------+
    | both Airy LiDARs +   | survivor belief:     | status: mode, found, |
    | TravNet ground map   | where could someone  | decision log         |
    | (robot frame, 8 m)   | still be?            |                      |
    +----------------------+----------------------+----------------------+

The ground truth is never drawn during the mission; at the end the true survivors are revealed on the map
(green ring = found, red cross = missed) for the audience.

Rendering is matplotlib's Agg canvas (no GUI toolkit needed); the live window and the MP4 use OpenCV.
"""

from __future__ import annotations

import math
import textwrap

import numpy as np
from matplotlib import colormaps
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.patches import Polygon, Rectangle

from common import HFOV
from geometry import BLOCKED, CROUCH, DROP, FREE
from search_env import BUDGET, CAM_R, RES, UNKNOWN
from trav_data import HALF

BG, PANEL, FG, MUTED = "#0d1117", "#161b22", "#e6edf3", "#8b949e"
GREEN, YELLOW, RED, CYAN = "#3fb950", "#e3b341", "#f85149", "#39c5cf"
CLS_RGB = {UNKNOWN: "#1f262e", FREE: "#c9d1d9", CROUCH: "#d29922", BLOCKED: "#58739b", DROP: "#a371f7"}


def _rgb(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], np.float32) / 255.0


LUT = np.stack([_rgb(CLS_RGB[k]) for k in (UNKNOWN, FREE, CROUCH, BLOCKED, DROP)])     # index = class + 1
BG_RGB = _rgb(BG)


def _robot_poly(x, y, yaw, L=0.45, W=0.32):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(L / 2, 0), (-L / 2, W / 2), (-L / 4, 0), (-L / 2, -W / 2)]
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]


class MissionDashboard:
    def __init__(self, env, title: str, policy_name: str, show: bool = True, video: str | None = None, fps: int = 12):
        import cv2

        self.cv2 = cv2
        self.env, self.policy, self.show, self.fps = env, None, show, fps
        self.chase = None
        self.n_frames = 0
        self.writer = None
        if video:
            self.writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), fps, (1920, 1080))
            if not self.writer.isOpened():
                raise RuntimeError(f"cannot write video {video}")
        if show:
            cv2.namedWindow("Morphobot mission", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Morphobot mission", 1280, 720)

        fig = self.fig = Figure(figsize=(19.2, 10.8), dpi=100, facecolor=BG)
        self.canvas = FigureCanvasAgg(fig)
        gs = fig.add_gridspec(3, 3, height_ratios=[0.16, 1, 1], left=0.012, right=0.988, top=0.99, bottom=0.015,
                              wspace=0.07, hspace=0.15)
        self.ax_head = fig.add_subplot(gs[0, :])
        self.ax_chase, self.ax_cam, self.ax_map = (fig.add_subplot(gs[1, k]) for k in range(3))
        self.ax_lidar, self.ax_bel, self.ax_stat = (fig.add_subplot(gs[2, k]) for k in range(3))
        for ax in fig.axes:
            ax.set_facecolor(PANEL)
            ax.tick_params(colors=MUTED, labelsize=7, length=2)
            for s in ax.spines.values():
                s.set_color("#30363d")
        for ax in (self.ax_head, self.ax_stat):
            ax.axis("off")

        # header
        h = self.ax_head
        h.set_xlim(0, 1)
        h.set_ylim(0, 1)
        h.text(0.0, 0.84, "MORPHOBOT  |  AI search & rescue", color=FG, fontsize=20, weight="bold", va="center")
        h.text(0.0, 0.50, title, color=MUTED, fontsize=11, va="center")
        self.t_mode = h.text(0.0, 0.13, "", color=YELLOW, fontsize=13, va="center", weight="bold")
        self.t_clock = h.text(1.0, 0.84, "", color=FG, fontsize=18, ha="right", va="center", family="monospace")
        h.text(0.74, 0.62, "mission time used (15 min budget)", color=MUTED, fontsize=9, va="center")
        h.add_patch(Rectangle((0.74, 0.40), 0.26, 0.14, color="#21262d"))
        self.bar = Rectangle((0.74, 0.40), 0.0, 0.14, color=CYAN)
        h.add_patch(self.bar)
        self.t_found = h.text(1.0, 0.13, "", color=GREEN, fontsize=13, ha="right", va="center", weight="bold")

        # 3-D follow view
        a = self.ax_chase
        self.im_chase = a.imshow(np.zeros((360, 640, 3), np.uint8))
        a.set_xticks([])
        a.set_yticks([])
        a.set_title("Gazebo 3-D view (follow camera)", color=FG, fontsize=11, loc="left")
        self.t_nochase = a.text(320, 180, "3-D follow view needs the demo world:\nbash run_mission_sim.sh <seed> --demo",
                                color=MUTED, ha="center", va="center", fontsize=11)

        # robot camera
        a = self.ax_cam
        self.im_cam = a.imshow(np.zeros((360, 640, 3), np.uint8))
        a.set_xticks([])
        a.set_yticks([])
        a.set_title("robot camera  +  PersonNet v4 survivor detector", color=FG, fontsize=11, loc="left")
        self.cam_art = []

        # map
        a = self.ax_map
        e = env
        ext = [e.x0, e.x0 + e.nx * RES, e.y0, e.y0 + e.ny * RES]
        self.im_map = a.imshow(np.zeros((e.ny, e.nx, 3)), origin="lower", extent=ext, interpolation="nearest")
        (self.l_trail,) = a.plot([], [], color=CYAN, lw=1.6, alpha=0.9)
        (self.l_path,) = a.plot([], [], color="white", lw=1.2, ls="--", alpha=0.8)
        self.p_fov = Polygon([[0, 0]] * 3, closed=True, color=YELLOW, alpha=0.18, lw=0)
        self.p_robot = Polygon([[0, 0]] * 4, closed=True, color=CYAN, ec="white", lw=0.8, zorder=6)
        a.add_patch(self.p_fov)
        a.add_patch(self.p_robot)
        self.s_cand = a.scatter([], [], s=160, facecolors="none", edgecolors=YELLOW, linewidths=2.0, zorder=7)
        self.s_conf = a.scatter([], [], s=320, marker="*", color=GREEN, edgecolors="white", linewidths=0.8, zorder=8)
        self.s_found = a.scatter([], [], s=520, facecolors="none", edgecolors=GREEN, linewidths=2.5, zorder=9)
        self.s_miss = a.scatter([], [], s=260, marker="x", color=RED, linewidths=3.0, zorder=9)
        ix0, ix1, iy0, iy1 = e.truth["interior"]
        sx, sy = e.truth["robot_spawn"][:2]
        xs, ys = [ix0, ix1, sx], [iy0, iy1, sy]
        self.lim = (min(xs) - 1.0, max(xs) + 1.0, min(ys) - 1.0, max(ys) + 1.0)
        a.set_xlim(*self.lim[:2])
        a.set_ylim(*self.lim[2:])
        a.set_aspect("equal")
        a.legend(handles=[Rectangle((0, 0), 1, 1, color=CLS_RGB[FREE], label="free"),
                          Rectangle((0, 0), 1, 1, color=CLS_RGB[CROUCH], label="crouch"),
                          Rectangle((0, 0), 1, 1, color=CLS_RGB[BLOCKED], label="blocked"),
                          Rectangle((0, 0), 1, 1, color=CLS_RGB[DROP], label="drop"),
                          Rectangle((0, 0), 1, 1, color=CLS_RGB[UNKNOWN], label="not seen yet")],
                 loc="lower right", fontsize=7, facecolor=PANEL, edgecolor="#30363d", labelcolor=FG, ncol=5,
                 handlelength=1.0, columnspacing=0.8)

        # LiDAR + TravNet (robot frame, forward = up)
        a = self.ax_lidar
        self.im_trav = a.imshow(np.zeros((80, 80, 3)), extent=[-HALF, HALF, -HALF, HALF], interpolation="nearest")
        self.s_pts = a.scatter([], [], s=1.4, c=[], cmap="viridis", vmin=-0.4, vmax=2.2, alpha=0.85, lw=0)
        a.add_patch(Polygon(_robot_poly(0, 0, math.pi / 2), closed=True, color=CYAN, ec="white", lw=0.8, zorder=5))
        a.set_xlim(-HALF, HALF)
        a.set_ylim(-HALF, HALF)
        a.set_aspect("equal")
        a.set_title("both Airy LiDARs  +  TravNet drivable-ground map (8 x 8 m)", color=FG, fontsize=11, loc="left")

        # belief
        a = self.ax_bel
        self.im_bel = a.imshow(np.zeros((e.ny, e.nx, 3)), origin="lower", extent=ext, interpolation="nearest")
        self.p_robot2 = Polygon([[0, 0]] * 4, closed=True, color=CYAN, ec="white", lw=0.8, zorder=6)
        a.add_patch(self.p_robot2)
        a.set_xlim(*self.lim[:2])
        a.set_ylim(*self.lim[2:])
        a.set_aspect("equal")
        self.t_bel = a.set_title("", color=FG, fontsize=11, loc="left")
        self.t_nobel = a.text(0.5, 0.5, "", color=MUTED, ha="center", va="center", fontsize=11, transform=a.transAxes)

        # status
        self.t_stat = self.ax_stat.text(0.01, 0.98, "", color=FG, fontsize=10.5, va="top", family="monospace",
                                        transform=self.ax_stat.transAxes, linespacing=1.35)
        self.inferno = colormaps["inferno"]

    # --------------------------------------------------------------------------------------------- update
    def update(self, env, chase=None, mode: str | None = None, log=None):
        if chase is not None:
            self.chase = chase
        e, pol = env, self.policy
        f = e.floor

        # header
        self.t_clock.set_text(f"t = {e.t:4.0f} s   floor {f}")
        self.bar.set_width(0.26 * min(e.t / BUDGET, 1.0))
        conf = [t for t in e.tracks if t.confirmed]
        self.t_found.set_text(f"survivors confirmed: {len(conf)}")
        self.t_mode.set_text(f"{mode or 'SENSE'}  |  {getattr(pol, 'last', '')}"[:115])

        # 3-D view
        if self.chase is not None:
            self.im_chase.set_data(self.chase)
            self.t_nochase.set_visible(False)

        # camera + detections
        if getattr(e, "last_rgb", None) is not None:
            self.im_cam.set_data(e.last_rgb)
            for art in self.cam_art:
                art.remove()
            self.cam_art = []
            for d in e.last_dets:
                x0, y0, x1, y1 = d["box"]
                ok = d["kept"]
                if not ok and d["score"] < 0.3:
                    continue
                col = GREEN if ok else MUTED
                r = Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=col, lw=2.2 if ok else 1.0, ls="-" if ok else "--")
                self.ax_cam.add_patch(r)
                label = f"survivor {d['score']:.2f}" + (f" | {d['dist']:.1f} m" if d.get("dist") is not None else "")
                t = self.ax_cam.text(x0, max(y0 - 4, 10), label if ok else f"{d['score']:.2f}", color=BG if ok else FG,
                                     fontsize=9, weight="bold", va="bottom",
                                     bbox=dict(boxstyle="square,pad=0.15", fc=col, ec="none", alpha=0.9))
                self.cam_art += [r, t]

        # map of the current floor
        rgb = LUT[e.known[f] + 1]
        if getattr(e, "allowed", None) is not None:      # outside the building footprint: dimmed, not "blocked"
            rgb = np.where(e.allowed[..., None], rgb, BG_RGB)
        self.im_map.set_data(rgb.transpose(1, 0, 2))
        tr = np.array([(x, y) if fl == f else (np.nan, np.nan) for fl, x, y, _ in e.trail])
        self.l_trail.set_data(tr[:, 0], tr[:, 1])
        p = np.array(getattr(e, "cur_path", []) or [(np.nan, np.nan)])
        self.l_path.set_data(p[:, 0], p[:, 1])
        self.p_robot.set_xy(_robot_poly(e.x, e.y, e.yaw))
        a = np.linspace(e.yaw - HFOV / 2, e.yaw + HFOV / 2, 12)
        self.p_fov.set_xy([(e.x, e.y)] + [(e.x + CAM_R * 0.5 * math.cos(v), e.y + CAM_R * 0.5 * math.sin(v)) for v in a])
        cand = [t.pos for t in e.tracks if t.floor == f and not t.confirmed]
        self.s_cand.set_offsets(np.array(cand).reshape(-1, 2))
        self.s_conf.set_offsets(np.array([t.pos for t in conf if t.floor == f]).reshape(-1, 2))
        self.ax_map.set_title(f"robot's own map, floor {f}   (- - path   o candidate   * confirmed)",
                              color=FG, fontsize=11, loc="left")

        # LiDAR + TravNet
        if getattr(e, "last_trav", None) is not None:
            pred, ev = e.last_trav
            img = np.where(ev[..., None], LUT[pred.astype(int) + 1], LUT[0])
            self.im_trav.set_data(img[::-1, ::-1])
            pts = e.last_pts
            self.s_pts.set_offsets(np.c_[-pts[:, 1], pts[:, 0]])
            self.s_pts.set_array(pts[:, 2])

        # belief
        bel = getattr(pol, "belief", None)
        if bel is not None:
            b = bel[f]
            dom = e.indoor[f]                  # the building as the robot has seen it (under a ceiling)
            img = np.where(dom[..., None], self.inferno(np.clip(b, 0, 1))[..., :3], BG_RGB)
            img[(e.known[f] == BLOCKED) & dom] = LUT[BLOCKED + 1] * 0.8
            for o in getattr(e, "openings", []):
                img[o["mask"]] = (0.22, 0.77, 0.81)
            self.im_bel.set_data(img.transpose(1, 0, 2))
            left = pol.fraction_left(e, f)
            self.t_bel.set_text(f"survivor belief, floor {f}: where could someone still be?   {100 * left:.0f}% left")
        else:
            self.t_nobel.set_text("this baseline keeps no survivor belief\n(it only explores)")
            self.t_bel.set_text("survivor belief")
        self.p_robot2.set_xy(_robot_poly(e.x, e.y, e.yaw))

        # status
        lines = [f"policy       {getattr(pol, 'name', '?')}",
                 f"mode         {mode or 'SENSE'}",
                 f"observations {e.n_obs}   models {1000 * e.t_infer / max(e.n_obs, 1):.0f} ms/frame",
                 f"candidates   {len([t for t in e.tracks if not t.confirmed])}   "
                 f"(confirmed after 3 sightings from 2 viewpoints)",
                 "", "CONFIRMED SURVIVORS"]
        for k, t in enumerate(conf):
            lines.append(f"  #{k + 1}  floor {t.floor}  ({t.pos[0]:5.1f}, {t.pos[1]:5.1f})  at t = {t.t_confirmed:.0f} s")
        if not conf:
            lines.append("  none yet")
        lines += ["", "DECISION"] + ["  " + s for s in textwrap.wrap(getattr(pol, "last", "") or "", 58)[:3]]
        if log:     # decisions and confirmations (single detections are drawn on the camera instead)
            keep = [s for s in log[-60:] if "detection p=" not in s and not s.startswith(("bridge:", "recording"))][-6:]
            lines += ["", "LOG"] + ["  " + s.strip()[:62] for s in keep]
        self.t_stat.set_text("\n".join(lines))
        self._emit()

    def final(self, env, score: dict, hold_s: float = 5.0):
        """Reveal the ground truth on the map (current floor) and hold the last frame."""
        e = env
        found, miss = [], []
        conf = [t for t in e.tracks if t.confirmed]
        for q in e.people:
            if q["floor"] != e.floor:
                continue
            hit = any(t.floor == q["floor"] and math.hypot(t.pos[0] - q["x"], t.pos[1] - q["y"]) < 1.0 for t in conf)
            (found if hit else miss).append((q["x"], q["y"]))
        self.s_found.set_offsets(np.array(found).reshape(-1, 2))
        self.s_miss.set_offsets(np.array(miss).reshape(-1, 2))
        self.t_mode.set_text(f"MISSION OVER  |  found {score['found']} of {score['survivors']} survivors, "
                             f"{score['false_confirmations']} false reports, {score['unsafe_steps']} unsafe moves, "
                             f"{score['time']:.0f} s")
        self.t_mode.set_color(GREEN if score["found"] == score["survivors"] else YELLOW)
        self.ax_map.set_title(f"floor {e.floor} with the TRUE survivors revealed:  O found   X missed",
                              color=FG, fontsize=11, loc="left")
        for _ in range(max(1, int(hold_s * self.fps))):
            self._emit(redraw=_ == 0)

    def snapshot(self, path):
        self.fig.savefig(path, facecolor=BG)

    def close(self):
        if self.writer is not None:
            self.writer.release()
        if self.show:
            self.cv2.destroyAllWindows()

    def _emit(self, redraw=True):
        if redraw:
            self.canvas.draw()
            self._buf = self.cv2.cvtColor(np.asarray(self.canvas.buffer_rgba())[:, :, :3], self.cv2.COLOR_RGB2BGR)
        if self.writer is not None:
            self.writer.write(self._buf)
        if self.show:
            self.cv2.imshow("Morphobot mission", self._buf)
            self.cv2.waitKey(1)
        self.n_frames += 1
