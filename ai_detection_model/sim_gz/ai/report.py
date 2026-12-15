"""The mission's final report in INSARAG marking style (as in the team's v3.1 simulator, morphobot-v3.1/report.js).

INSARAG Guidelines Vol. III, victim and structure marking [S]: victims numbered in the order found, the floor as
G (ground) / 1, the location from the entry point, the hazards met, and the time. The robot only reports; the rescue
team writes the marks on the building. Everything here comes from the robot's own map and estimates, never from the
building's ground truth.

Status: the camera cannot tell live from deceased, so every victim is "V-n, STATUS NOT ASSESSED" (INSARAG: L = live,
D = deceased, set by the rescuers). Location error: +-0.8 m = survivor location p90 0.81 m on the test buildings
(fusion.py) combined with LiDAR scan matching (~0.2 m mean in Gazebo).
"""

from __future__ import annotations

import datetime as dt
import math

LOC_ERR = 0.8           # m, see above
RES = 0.1


def _fl(f):
    return "G" if f == 0 else str(f)


def _hhmm(t0: dt.datetime, sec: float) -> str:
    return (t0 + dt.timedelta(seconds=sec)).strftime("%H%M")


def insarag(env, score: dict, start: dt.datetime, complete: bool, worksite: str = "") -> list[str]:
    """Report lines for a finished mission. complete: the policy ended the search itself (not out of time).
    Test site (score["site"], site_mission.py): the entrances it found, the one it used, the way out, and whether it
    is back at the base; distances are from the entry door it used."""
    _, x0, y0, _ = env.trail[0]                      # where the operator put it down: just inside the entrance
    site = score.get("site")
    if site and site.get("entry"):
        x0, y0 = site["entry"]["x"], site["entry"]["y"]
    L = [f"WORKSITE {worksite or 'S' + str(env.seed)} · 2 STOREYS · ROBOT MORPHOBOT-1 · {start:%d/%m} "
         f"{_hhmm(start, 0)}–{_hhmm(start, score['time'])}h · {'SEARCH COMPLETE' if complete else 'SEARCH INCOMPLETE (TIME)'}"]
    if site:
        acc = [f"{d['name'].upper()} {d['status']}" + (f" ({d['why'].upper()})" if d["why"] and d["status"] != "OPEN" else "")
               for d in site["doors"]]
        e = site.get("entry")
        L.append("ACCESS: " + (" · ".join(acc) if acc else "NO ENTRANCE SEEN") + " · ENTRY " +
                 (f"{e['name'].upper()} AT ({e['x']:.1f}, {e['y']:.1f}) T+{site['t_entered'] / 60:.1f} min" if e else "NONE"))
    conf = sorted([t for t in env.tracks if t.confirmed], key=lambda t: t.t_confirmed)
    L.append(f"VICTIMS {len(conf)} LOCATED (STATUS NOT ASSESSED: L / D BY THE RESCUE TEAM)")
    for k, t in enumerate(conf, 1):
        d = math.hypot(t.pos[0] - x0, t.pos[1] - y0)
        sc = t.score_sum / max(t.n_scored, 1)
        L.append(f"V-{k} FL {_fl(t.floor)} · {d:.1f} ± {LOC_ERR:.1f} m FROM ENTRY · MAP ({t.pos[0]:.1f}, {t.pos[1]:.1f}) · "
                 f"{_hhmm(start, t.t_confirmed)}h (T+{t.t_confirmed / 60:.1f} min) · {t.hits} SIGHTINGS · DETECTOR {sc:.2f}")
    hz = []
    for o in env.openings:
        hz.append(f"SLAB OPENING FL G→1 AT ({o['cx']:.1f}, {o['cy']:.1f}) {o['x1'] - o['x0']:.1f}×{o['y1'] - o['y0']:.1f} m")
    cov = []
    for f in (0, 1):
        ind = env.indoor[f]
        if ind.any():
            seen = ((env.known[f] != -1) & ind).sum() / ind.sum()
            cov.append(f"FL {_fl(f)} {seen:.0%} OF {ind.sum() * RES * RES:.0f} m²")
    L.append("HAZARDS: " + (" · ".join(hz) if hz else "NONE SEEN"))
    L.append("AREA SEARCHED: " + (" · ".join(cov) if cov else "-"))
    rejected = sum(1 for t in env.tracks if not t.confirmed and t.hits > 0)
    L.append(f"SIGHTINGS NOT CONFIRMED {rejected} · ROBOT NOW FL {_fl(env.floor)} AT MAP ({env.x:.1f}, {env.y:.1f})")
    if site:
        why = (site.get("return_reason") or "").upper()
        if site["returned_to_base"]:
            x = site.get("exit")
            L.append(f"RETURN: BACK AT BASE T+{site['t_home'] / 60:.1f} min ({why}) · WAY BACK {site['return_s']:.0f} s"
                     + (f" · EXIT {x['name'].upper()}" if x else ""))
        else:
            L.append("RETURN: NOT BACK AT BASE" + (f" ({why})" if why else " (OUT OF TIME)")
                     + " · RECOVER AT THE POSITION ABOVE")
    return L

