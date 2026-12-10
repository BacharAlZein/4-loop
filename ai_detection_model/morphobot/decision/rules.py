"""Locomotion-mode decision rules (port of the HTML sim's `Ck()`).

Decision tree (thresholds from configs/morphobot.yaml -> decision):

    P(person) >= 80 %                              -> STOP · VICTIM
    obstacle <= 5 cm:
        gap ok for driving height + 3 cm          -> DRIVE
        gap ok for crouched height + 3 cm         -> CROUCH UNDER
        otherwise                                 -> BLOCKED
    5 cm < obstacle <= 12 cm                       -> CRAWL
    obstacle > 12 cm and P(impassable) >= 85 %:
        ceiling opening >= 1.19 m                 -> FLY UP
        clear space above obstacle >= 0.80 m     -> FLY OVER
        otherwise                                 -> SCOUT (wheelie, look over)
    obstacle > 12 cm, P(impassable) < 85 %         -> EVALUATING

Note the built-in dual confirmation: the camera net is only consulted once
the LiDAR has already measured an obstacle taller than the crawl limit, so a
false "impassable" on flat ground can never trigger a transformation.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from morphobot.decision.profile import ProfileFeatures

ACTIONS = ["DRIVE", "CROUCH UNDER", "BLOCKED", "CRAWL", "FLY UP", "FLY OVER", "SCOUT",
           "EVALUATING", "STOP · VICTIM"]


@dataclass
class Rule:
    value: float | None
    ok: bool | None
    extra: dict = field(default_factory=dict)


@dataclass
class Decision:
    action: str
    branch: list
    rules: dict
    near: bool
    near_dist: float


def decide(pf: ProfileFeatures, p_imp: float | None, p_person: float, dcfg, robot) -> Decision:
    h = pf.h_obs
    d_obs = pf.obstacle_dist
    can_drive_under = pf.gap is None or pf.gap >= robot.height_drive + dcfg.height_margin
    can_crouch_under = pf.gap is not None and pf.gap >= robot.height_crouch + dcfg.height_margin
    need_open = robot.footprint_len + 2 * dcfg.open_margin

    rules = {
        "person": Rule(p_person, p_person >= dcfg.person_gate),
        "step": Rule(h, h <= dcfg.step_max),
        "gap": Rule(pf.gap, None if can_drive_under else can_crouch_under),
        "crawl": Rule(h, dcfg.step_max < h <= dcfg.crawl_max),
        "imp": Rule(p_imp, p_imp is not None and p_imp >= dcfg.impassable_gate),
        "open": Rule(pf.opening.length if pf.opening else None,
                     pf.opening is not None and pf.opening.length >= need_open, {"need": need_open}),
        "over": Rule(pf.clear_above if np.isfinite(pf.clear_above) else None,
                     pf.clear_above >= dcfg.fly_over_clear),
    }

    if rules["person"].ok:
        action, branch = "STOP · VICTIM", ["person"]
    elif rules["step"].ok:
        if can_drive_under:
            action, branch = "DRIVE", ["step", "drive"]
        elif can_crouch_under:
            action, branch = "CROUCH UNDER", ["step", "gap", "crouch"]
        else:
            action, branch = "BLOCKED", ["step", "gap"]
    elif rules["crawl"].ok:
        action, branch = "CRAWL", ["crawl"]
    elif rules["imp"].ok:
        if rules["open"].ok:
            action, branch = "FLY UP", ["tall", "imp", "open"]
        elif rules["over"].ok:
            action, branch = "FLY OVER", ["tall", "imp", "over"]
        else:
            action, branch = "SCOUT", ["tall", "imp", "scout"]
    else:
        action, branch = "EVALUATING", ["tall", "imp"]

    # CROUCH UNDER and BLOCKED are both about the overhead gap, so "near" is measured to the gap
    near_dist = pf.gap_dist if action in ("CROUCH UNDER", "BLOCKED") else d_obs
    near_at = {"CRAWL": dcfg.crawl_at, "SCOUT": dcfg.scout_at}.get(action, dcfg.stop_at)
    rules["near"] = Rule(near_dist, near_dist <= near_at, {"at": near_at})
    return Decision(action, branch, rules, near_dist <= near_at, near_dist)
