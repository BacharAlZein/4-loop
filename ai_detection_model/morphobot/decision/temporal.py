"""Temporal gating of per-frame network confidences (new in FYP2).

A single frame at 0.86 must not transform the robot: dust, motion blur or a
partially-seen obstacle produce one-frame spikes.  The gate therefore uses

    p_ema(k)  = alpha * p(k) + (1 - alpha) * p_ema(k-1)          exponential smoothing
    latched   = p_ema >= gate  for N consecutive frames           confirmation
    released  = p_ema <  gate - hysteresis                        no chattering

With alpha = 0.35, N = 4 at 15 FPS the gate adds ~0.27 s of latency, far
below the ~2 s the robot needs to reach the stop distance at 0.3 m/s.
"""

from __future__ import annotations


class TemporalGate:
    def __init__(self, gate: float, alpha: float = 0.35, confirm_frames: int = 4, hysteresis: float = 0.10):
        self.gate, self.alpha, self.n, self.hyst = gate, alpha, confirm_frames, hysteresis
        self.reset()

    def reset(self):
        self.ema = None
        self.count = 0
        self.latched = False

    def update(self, p: float | None) -> float | None:
        """Feed one frame; returns the value the decision layer should use (None = net paused)."""
        if p is None:
            self.reset()
            return None
        self.ema = p if self.ema is None else self.alpha * p + (1 - self.alpha) * self.ema
        if self.ema >= self.gate:
            self.count += 1
            if self.count >= self.n:
                self.latched = True
        else:
            self.count = 0
            if self.ema < self.gate - self.hyst:
                self.latched = False
        # report the smoothed value, but never let it cross the gate until confirmed
        if self.latched:
            return max(self.ema, self.gate)
        return min(self.ema, self.gate - 1e-6)
