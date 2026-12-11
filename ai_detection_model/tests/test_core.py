"""Unit / integration tests for the morphobot stack.  Run:  python -m pytest -q tests"""

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from morphobot.config import load_config  # noqa: E402
from morphobot.decision.profile import Obstacle, Opening, ProfileFeatures  # noqa: E402
from morphobot.decision.rules import decide  # noqa: E402
from morphobot.decision.temporal import TemporalGate  # noqa: E402
from morphobot.geometry import rpy_to_matrix, se2_between, se2_compose  # noqa: E402
from morphobot.localization.icp import PointToLineICP  # noqa: E402
from morphobot.mapping.multilevel import MODE_CROUCH, MODE_CRAWL, MODE_DRIVE, MultiLevelMap  # noqa: E402
from morphobot.mapping.voxel_map import VoxelMap  # noqa: E402
from morphobot.planning.planner import MultiModalPlanner  # noqa: E402
from morphobot.sim.robot import SimRobot  # noqa: E402
from morphobot.sim.sensors import Lidar2D  # noqa: E402
from morphobot.sim.world import KINDS, World  # noqa: E402

CFG = load_config()
WORLD = World.collapsed_building()


# ----------------------------------------------------------------------------- world
def test_world_matches_html_sim_geometry():
    up = np.array([[0, 0, 1.0]])
    h = WORLD.raycast(np.array([[-4.9, 0, 0.1]]), up, 12)
    assert abs(h.t[0] + 0.1 - 0.48) < 1e-3 and KINDS[h.kind[0]] == "slab" and h.normal_z[0] == -1   # beam underside
    h = WORLD.raycast(np.array([[-1.1, 0, 0.5]]), up, 12)
    assert abs(h.t[0] + 0.5 - 5.8) < 1e-3                                                            # through the opening
    h = WORLD.raycast(np.array([[1.0, 0, 4.0]]), -up, 12)
    assert abs(4.0 - h.t[0] - 3.0) < 1e-3 and h.normal_z[0] == 1                                     # floor 1 top
    assert len(WORLD.c) == 151


def test_pitch_convention_nose_down_positive():
    fwd = rpy_to_matrix(0, np.deg2rad(10), 0) @ np.array([1.0, 0, 0])
    assert fwd[2] < 0


# ----------------------------------------------------------------------------- decision
def _pf(h=0.0, d0=np.inf, gap=None, gap_dist=np.inf, opening=None, clear=np.inf, low=False):
    obs = Obstacle(h, d0, d0 + 0.3) if h > 0 else None
    return ProfileFeatures(obs, d0 if obs else np.inf, gap, gap_dist, low, True, opening, clear)


@pytest.mark.parametrize("kw,p_imp,p_person,expected", [
    (dict(), 0.1, 0.0, "DRIVE"),
    (dict(h=0.04, d0=0.5), 0.1, 0.0, "DRIVE"),                       # <= 5 cm
    (dict(gap=0.50, gap_dist=0.6), 0.1, 0.0, "CROUCH UNDER"),        # 0.473 <= gap < 0.565
    (dict(gap=0.45, gap_dist=0.6), 0.1, 0.0, "BLOCKED"),             # below crouch height
    (dict(h=0.10, d0=0.3), 0.1, 0.0, "CRAWL"),                       # 5-12 cm
    (dict(h=1.5, d0=0.8, opening=Opening(0.0, 1.4)), 0.9, 0.0, "FLY UP"),
    (dict(h=0.6, d0=0.8, clear=1.0), 0.9, 0.0, "FLY OVER"),
    (dict(h=0.6, d0=0.5, clear=0.3), 0.9, 0.0, "SCOUT"),
    (dict(h=0.6, d0=0.8, clear=1.0), 0.7, 0.0, "EVALUATING"),        # camera below 85 %
    (dict(), 0.1, 0.85, "STOP · VICTIM"),
])
def test_decision_tree_matches_sim(kw, p_imp, p_person, expected):
    d = decide(_pf(**kw), p_imp, p_person, CFG.decision, CFG.robot)
    assert d.action == expected


@pytest.mark.parametrize("kw,p_imp", [
    (dict(h=0.6, d0=0.5, clear=1.0), 0.40),      # tall obstacle, camera not past 85 % -> EVALUATING
    (dict(gap=0.40, gap_dist=0.5), 0.10),        # gap too low even to crouch -> BLOCKED
])
def test_mission_halts_when_camera_does_not_confirm(kw, p_imp):
    from morphobot.decision.mission import MissionFSM
    d = decide(_pf(**kw), p_imp, 0.0, CFG.decision, CFG.robot)
    assert d.action in ("EVALUATING", "BLOCKED") and d.near
    fsm = MissionFSM(CFG, start_x=-9.6, door_x=-7.5, state="wheels")
    pf = SimpleNamespace(obstacle_dist=kw.get("d0", np.inf), gap_dist=kw.get("gap_dist", np.inf), gap=kw.get("gap"),
                         h_obs=kw.get("h", 0.0), opening=None)
    cmd = fsm.step(80.0, 0.05, pose=(-1.5, 0.0, 0.0), v=0.0, settled=True, flying=False, pf=pf, upper_pf=None,
                   decision=d, floor_profile=None)
    assert cmd.v == 0.0 and fsm.state == "wheels"   # holds position, no transformation started


def test_camera_alone_cannot_trigger_flight():
    # flat ground (no LiDAR obstacle) with a 99 % "impassable" frame -> still DRIVE
    assert decide(_pf(), 0.99, 0.0, CFG.decision, CFG.robot).action == "DRIVE"


def test_temporal_gate_needs_consecutive_frames():
    g = TemporalGate(0.85, alpha=1.0, confirm_frames=4, hysteresis=0.1)
    outs = [g.update(p) for p in (0.9, 0.9, 0.9)]
    assert all(o < 0.85 for o in outs)                  # not yet confirmed
    assert g.update(0.9) >= 0.85 and g.latched          # 4th frame latches
    assert g.update(0.80) >= 0.85                       # inside hysteresis band: stays latched
    assert g.update(0.70) < 0.85 and not g.latched      # below gate - 0.10: releases
    g.reset()
    assert [g.update(p) >= 0.85 for p in (0.95, 0.2, 0.95, 0.95)] == [False] * 4   # a dip resets the count


# ----------------------------------------------------------------------------- localisation
def test_icp_recovers_known_motion():
    from morphobot.localization.icp import level_scan_points
    lid = Lidar2D("top", CFG.sensors.lidar.top.xyz, [0, 0, 0], noise_std=0.005, seed=3)
    x0 = -4.4                                            # flat stretch between beam and blocks
    r = SimRobot(CFG, WORLD, x0, 0.0)
    s0 = lid.scan(WORLD, r.body.T(), 0)
    motion = np.array([0.20, 0.03, np.deg2rad(4)])
    r.x, r.y, r.yaw = se2_compose((x0, 0, 0), motion)
    r.body = r._compute_body()
    s1 = lid.scan(WORLD, r.body.T(), 0.1)
    icp = PointToLineICP()
    icp.set_reference(level_scan_points(s0, 0.0, 0.0))
    res = icp.match(level_scan_points(s1, r.body.roll, r.body.pitch), guess=(0.15, 0.0, 0.0))
    assert res is not None
    # ICP estimates the motion of the SENSOR frame (mounted 0.11 m behind base_link)
    off = np.array([CFG.sensors.lidar.top.xyz[0], CFG.sensors.lidar.top.xyz[1], 0.0])
    expected = se2_compose(se2_compose(-off, motion), off)
    err = se2_between(expected, res.pose)
    assert abs(err[1]) < 0.02 and abs(err[2]) < np.deg2rad(0.5)


def test_icp_covariance_flags_featureless_corridor():
    """Two parallel walls constrain y and yaw but not x: cov_xx must dominate,
    so the EKF falls back on wheel odometry along the corridor."""
    xs = np.linspace(-4, 4, 200)
    walls = np.vstack([np.stack([xs, np.full_like(xs, 1.3)], 1), np.stack([xs, np.full_like(xs, -1.3)], 1)])
    icp = PointToLineICP()
    icp.set_reference(walls)
    res = icp.match(walls + [0.0, 0.0], guess=(0.0, 0.0, 0.0))
    assert res is not None and res.cov[0, 0] > 100 * res.cov[1, 1]


# ----------------------------------------------------------------------------- mapping + planning
@pytest.fixture(scope="module")
def corridor_map():
    """Drive (with body nod) from -6.6 to -2.2 along the centre line, scanning with both LiDARs."""
    L = CFG.sensors.lidar
    top = Lidar2D("top", L.top.xyz, L.top.rpy, seed=1)
    front = Lidar2D("front", L.front.xyz, L.front.rpy, seed=2)
    r = SimRobot(CFG, WORLD, -6.6, 0.0)
    r.nod_enabled = True
    vm = VoxelMap(CFG.mapping)
    while r.x < -2.2:
        mode = "crouch" if -5.6 < r.x < -4.3 else ("crawl" if -3.5 < r.x < -2.4 else "drive")
        r.command(mode, 0.5 if mode != "crawl" else 0.2)
        r.step(0.1)
        T = r.body.T()
        for li in (top, front):
            vm.insert_scan(li.scan(WORLD, T, r.t), T @ li.T_base_sensor)
    return vm, MultiLevelMap(vm, CFG, levels=(0,))


def test_map_finds_beam_clearance_and_block_steps(corridor_map):
    _, mlm = corridor_map
    L0 = mlm[0]
    i, j = L0.xy_to_ij(-4.9, 0.0)
    assert 0.44 < L0.clearance[i, j] < 0.52                       # beam underside 0.48 m
    assert L0.mode_map[i, j] == MODE_CROUCH
    i, j = L0.xy_to_ij(-2.9, 0.0)
    assert 0.08 < L0.elevation[i, j] < 0.13                       # 8-12 cm blocks
    assert L0.mode_map[i, j] == MODE_CRAWL
    i, j = L0.xy_to_ij(-6.2, 0.0)
    assert L0.mode_map[i, j] == MODE_DRIVE


def test_planner_uses_crouch_and_crawl(corridor_map):
    _, mlm = corridor_map
    p = MultiModalPlanner(mlm, CFG, roi=CFG.mission.roi)
    # map-only planning: unobserved cells beside the beam must not be used as a bypass
    plan = p.plan((-6.3, 0.0), 0, (-2.0, 0.0), 0, modes=["drive", "crouch", "crawl"], allow_unknown=False)
    assert plan.found
    modes = [s.mode for s in plan.segments]
    assert "crouch" in modes and "crawl" in modes
    assert not p.plan((-6.3, 0.0), 0, (-2.0, 0.0), 0, modes=["drive"], allow_unknown=False).found


def test_voxel_map_free_and_occupied(corridor_map):
    vm, _ = corridor_map
    occ, free = vm.occupied(), vm.free()
    assert occ.sum() > 1000 and free.sum() > 10 * occ.sum()
    st = vm.stats()
    assert st["scans"] > 100
