"""Safety supervisor: checks that must PASS before any transformation command.

Implements FYP1 report III.2.2 ("the AI layer should act as a decision-support
module, while the final transition should pass through predefined safety
checks ... obstacle distance, battery level, motor status, module angle, and
safe takeoff space").  Each check returns PASS/FAIL with the measured value
so the log reads like the sim's rule panel.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Check:
    name: str
    ok: bool
    value: str


class SafetySupervisor:
    def __init__(self, cfg):
        self.cfg = cfg

    def takeoff_clearance(self, top_ranges: np.ndarray) -> float:
        """Smallest horizontal distance seen by the TOP LiDAR (props must clear it)."""
        fin = top_ranges[np.isfinite(top_ranges)]
        return float(fin.min()) if len(fin) else np.inf

    def check_takeoff(self, *, speed, tilt_deg, battery_frac, top_ranges, opening_ok, p_imp_latched,
                      lidar_h, flight_energy_wh) -> list[Check]:
        r = self.cfg.robot
        d = self.cfg.decision
        half_diag = 0.5 * np.hypot(r.footprint_len, r.footprint_wid)
        clear = self.takeoff_clearance(top_ranges)
        reserve = flight_energy_wh / self.cfg.planning.battery_wh + 0.20   # 20 % landing reserve
        return [
            Check("stationary", abs(speed) < 0.01, f"{speed:.3f} m/s"),
            Check("tilt < 10 deg", tilt_deg < 10, f"{tilt_deg:.1f} deg"),
            Check("battery >= flight + 20 %", battery_frac >= reserve, f"{battery_frac*100:.0f} % (need {reserve*100:.0f} %)"),
            Check("prop clearance (top LiDAR)", clear > half_diag - 0.12, f"{clear:.2f} m vs {half_diag - 0.12:.2f} m"),
            Check("opening / clear space confirmed", bool(opening_ok), str(bool(opening_ok))),
            Check("P(imp) latched by temporal gate", bool(p_imp_latched), str(bool(p_imp_latched))),
            Check("LiDAR confirms obstacle > crawl limit", lidar_h > d.crawl_max, f"{lidar_h:.2f} m"),
        ]

    def check_servos(self, legs_deg, target_deg, tol=3.0) -> Check:
        err = max(abs(a - b) for a, b in zip(legs_deg, target_deg)) if legs_deg else 0.0
        return Check("servo angles verified", err <= tol, f"max error {err:.1f} deg")

    @staticmethod
    def all_ok(checks: list[Check]) -> bool:
        return all(c.ok for c in checks)
