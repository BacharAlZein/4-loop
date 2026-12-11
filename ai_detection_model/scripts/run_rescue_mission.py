"""Closed-loop simulation of the morphobot-sim-v2.0 rescue mission in Python.

World   : the HTML sim's collapsed apartment block (151 boxes, exported verbatim)
Sensors : 2 x 2-D LiDAR (TOP horizontal, FRONT vertical), odometry, IMU, baro, GNSS
Nets    : the sim's modelled P(impassable) / P(person) stand-ins (no rendered camera
          frames exist in a Python sim); on the robot these come from TerrainNet v2
          and the person detector -- see morphobot/perception/
Stack   : morphobot.system.MorphobotStack -- estimated poses only, never ground truth

Outputs (outputs/mission/):
  summary.json, events.json, telemetry.csv     what happened and when
  heatmaps_level{0,1}.png                      elevation / clearance / step / roughness /
                                               traversability / mode map (+ planned path)
  map_section.png                              x-z cross-section of the 3-D map + trajectory
  map_3d.png, cloud.ply, occupied_voxels.ply   the reconstructed 3-D environment
  plan.png, plan.json                          the multi-modal path and its mode schedule
  timeline.png, localisation.png               decisions, gates, battery, pose error
  layers.npz                                   every heatmap layer as arrays

Run:
    python scripts/run_rescue_mission.py            # ~2-4 min on a laptop CPU
    python scripts/run_rescue_mission.py --no-nod   # ablation: no body-nod scanning
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from morphobot.config import load_config  # noqa: E402
from morphobot.decision.profile import analyse_profile, profile_from_scan  # noqa: E402
from morphobot.mapping.voxel_map import save_ply  # noqa: E402
from morphobot.sim.robot import SimRobot  # noqa: E402
from morphobot.sim.sensors import Lidar2D, ModelledNets, Proprioception, camera_pose  # noqa: E402
from morphobot.sim.world import World  # noqa: E402
from morphobot.system import MorphobotStack  # noqa: E402


def battery_power(cfg, robot, cmd_mode):
    p = cfg.planning.power_w
    if robot.mode == "fly" or robot.landing:
        return p.fly
    if robot.transition_left > 0:
        return 25.0 + 8 * 7.0            # idle + 8 servos under load
    return vars(p).get(robot.mode, p.drive) if robot.mode != "wheelie" else p.fly * 0.25


def run(args):
    cfg = load_config(args.config)
    world = World.collapsed_building()
    L = cfg.sensors.lidar
    top = Lidar2D("top", L.top.xyz, L.top.rpy, L.rays, L.range_max, L.range_min, L.range_noise_std, seed=11)
    front = Lidar2D("front", L.front.xyz, L.front.rpy, L.rays, L.range_max, L.range_min, L.range_noise_std, seed=12)
    proprio = Proprioception(cfg, seed=args.seed)
    nets = ModelledNets(world, fov_y_deg=cfg.sensors.camera.fov_y_deg)

    x0, y0 = cfg.mission.start
    robot = SimRobot(cfg, world, x0, y0)
    stack = MorphobotStack(cfg, x0, y0, 0.0)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    dt = 1.0 / L.rate_hz
    t = 0.0
    used_wh = 0.0
    rows, truth = [], []
    plan_snapshots = []
    wall0 = time.time()
    next_plan = args.plan_every

    while t < args.max_time and not stack.fsm.done:
        body = robot.body
        T_true = body.T()
        s_top = top.scan(world, T_true, t)
        s_front = front.scan(world, T_true, t)
        odom = proprio.odom(t, body.as_tuple(), robot.mode, robot.flying)
        baro = proprio.baro(body.z)
        gnss = proprio.gnss(body.x, body.y, cfg.mission.door_x)

        # --- modelled nets (ground-truth geometry, like the HTML sim's Dk / Yk)
        ground_cfg = robot.mode in ("drive", "crouch", "crawl", "wheelie") and robot.settled
        gt_scan = front.scan(world, T_true, t, noise=False)
        gt_ps = profile_from_scan(gt_scan, T_true @ front.T_base_sensor, body.yaw, robot.floor_z, use_gt_normals=True)
        gt_pf = analyse_profile(gt_ps, cfg.decision, cfg.robot, 0.0, cfg.building.ceiling_clear)
        p_imp_raw = nets.p_impassable(gt_pf, t, paused=not ground_cfg)
        cp, cf, cu = camera_pose(cfg, T_true)
        p_person_raw, vis, _ = nets.p_person(cp, cf, cu, t)

        speed = robot.v + float(np.random.default_rng(int(t * 10)).normal(0, 0.003))
        cmd, tel, dec = stack.step(
            t, dt, top_scan=s_top, front_scan=s_front, odom=odom, baro=baro, gnss=gnss,
            p_imp_raw=p_imp_raw, p_person_raw=p_person_raw, robot_mode=robot.mode,
            settled=robot.settled, flying=robot.flying, battery_frac=1 - used_wh / cfg.planning.battery_wh,
            speed=speed)

        robot.nod_enabled = cmd.nod and not args.no_nod
        robot.command(cmd.mode, cmd.v, cmd.z_target, cmd.yaw_rate)
        used_wh += battery_power(cfg, robot, cmd.mode) * dt / 3600.0
        robot.step(dt)

        row = asdict(tel)
        row.update(true_x=body.x, true_y=body.y, true_z=body.z, true_yaw=body.yaw, true_pitch=body.pitch,
                   robot_mode=robot.mode, battery_wh=used_wh, victim_visible=vis)
        rows.append(row)
        truth.append(body.as_tuple())

        if args.plan_every and t >= next_plan:
            next_plan += args.plan_every
            stack.build_map()
            plan, _ = stack.plan_to(cfg.mission.goal[:2], cfg.mission.goal[2])
            plan_snapshots.append({"t": round(t, 1), "x": round(tel.pose[0], 2), "found": plan.found,
                                   "energy_kj": round(plan.energy_j / 1000, 2) if plan.found else None,
                                   "schedule": plan.schedule()})
            print(f"  t={t:6.1f}s x={tel.pose[0]:6.2f} replan: {plan.schedule()}", flush=True)
        t += dt
        if int(t / dt) % 200 == 0:
            print(f"t={t:6.1f}s state={stack.fsm.state:10s} stage={stack.fsm.stage:2d} mode={robot.mode:7s} "
                  f"x={body.x:6.2f} z={body.z:5.2f} ({time.time() - wall0:.0f}s wall)", flush=True)

    sim_wall = time.time() - wall0
    print(f"Mission finished at t={t:.1f}s (state {stack.fsm.state}), wall {sim_wall:.0f}s")

    # ------------------------------------------------------------------ final map + plan
    mlm = stack.build_map()
    plan, planner = stack.plan_to(cfg.mission.goal[:2], cfg.mission.goal[2])
    # the path the robot itself would replay from the start, on the final map
    from morphobot.planning.planner import MultiModalPlanner
    planner0 = MultiModalPlanner(mlm, cfg, roi=cfg.mission.roi)
    full_plan = planner0.plan(cfg.mission.start, 0, cfg.mission.goal[:2], cfg.mission.goal[2])
    baselines = {
        "ground_only": planner0.plan(cfg.mission.start, 0, cfg.mission.goal[:2], cfg.mission.goal[2],
                                     modes=["drive", "crouch", "crawl"]),
        "no_crouch_no_crawl": planner0.plan(cfg.mission.start, 0, cfg.mission.goal[:2], cfg.mission.goal[2],
                                            modes=["drive", "fly"]),
    }

    # ------------------------------------------------------------------ write outputs
    est = np.array([[r["pose"][0], r["pose"][1], r["pose"][3]] for r in rows])
    tru = np.array([[r["true_x"], r["true_y"], r["true_z"]] for r in rows])
    err = est - tru
    summary = {
        "mission_time_s": round(t, 1), "final_state": stack.fsm.state, "stage_reached": stack.fsm.stage,
        "victim_report": stack.fsm.report, "battery_used_wh": round(used_wh, 2),
        "battery_used_pct": round(100 * used_wh / cfg.planning.battery_wh, 1),
        "localisation_rmse_m": {"x": float(np.sqrt((err[:, 0] ** 2).mean())), "y": float(np.sqrt((err[:, 1] ** 2).mean())),
                                "z": float(np.sqrt((err[:, 2] ** 2).mean())), "final_xy_error": float(np.hypot(*err[-1, :2]))},
        "icp_update_fraction": float(np.mean([r["icp_used"] for r in rows])),
        "map": stack.vm.stats(), "map_levels": mlm.summary(),
        "plan_from_start": {"found": full_plan.found, "schedule": full_plan.schedule(),
                            "energy_kj": round(full_plan.energy_j / 1000, 2), "time_s": round(full_plan.time_s, 1),
                            "segments": [asdict(s) for s in full_plan.segments]},
        "baselines": {k: {"found": v.found, "schedule": v.schedule()} for k, v in baselines.items()},
        "replans_during_mission": plan_snapshots,
        "nod_scanning": not args.no_nod, "wall_time_s": round(sim_wall, 1),
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
    (out / "events.json").write_text(json.dumps(stack.fsm.events, indent=1))
    (out / "plan.json").write_text(json.dumps({"points": full_plan.points,
                                               "segments": [asdict(s) for s in full_plan.segments]}, default=float))
    with open(out / "telemetry.csv", "w", newline="") as f:
        flat = []
        for r in rows:
            r = dict(r)
            x, y, yaw, z = r.pop("pose")
            r.update(est_x=x, est_y=y, est_yaw=yaw, est_z=z)
            flat.append(r)
        w = csv.DictWriter(f, fieldnames=list(flat[0].keys()))
        w.writeheader()
        w.writerows(flat)

    vm = stack.vm
    np.savez_compressed(out / "voxel_map.npz", L=vm.L, zsum=vm.zsum, zcnt=vm.zcnt, up=vm.up_cnt,
                        lo=vm.lo, vs=vm.vs, shape=np.array(vm.shape))
    cloud = stack.vm.assembled_cloud()
    sub = cloud[:: max(1, len(cloud) // 400_000)]
    save_ply(out / "cloud.ply", sub)
    occ = stack.vm.occupied_points()
    save_ply(out / "occupied_voxels.ply", occ)
    layers = {}
    for Lv in mlm.levels:
        for name in ("elevation", "elevation_raw", "clearance", "step", "slope", "roughness", "traversability",
                     "mode_map", "air_ok", "open_up", "inpainted"):
            layers[f"L{Lv.level}_{name}"] = getattr(Lv, name)
        layers[f"L{Lv.level}_origin_res"] = np.array([*Lv.origin, Lv.res])
    np.savez_compressed(out / "layers.npz", **layers)

    if not args.no_plots:
        from morphobot.viz import plots
        plots.heatmaps(mlm, full_plan, out, cfg)
        plots.section(stack.vm, rows, out, cfg)
        plots.cloud3d(occ, full_plan, rows, out)
        plots.plan_view(mlm, full_plan, out, cfg)
        plots.timeline(rows, stack.fsm.events, cfg, out)
        plots.localisation(rows, out)
    print(json.dumps({k: summary[k] for k in ("mission_time_s", "final_state", "stage_reached", "victim_report",
                                              "battery_used_pct", "localisation_rmse_m", "plan_from_start")},
                     indent=2, default=float))
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default=str(ROOT / "outputs" / "mission"))
    ap.add_argument("--max-time", type=float, default=600.0)
    ap.add_argument("--plan-every", type=float, default=20.0, help="replan period in sim seconds (0 = off)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-nod", action="store_true")
    ap.add_argument("--no-plots", action="store_true")
    run(ap.parse_args())


if __name__ == "__main__":
    main()
