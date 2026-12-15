"""Benchmark search policies over many unseen buildings: how many survivors, how fast, how safely?

    python sim_gz/ai/bench_search.py                          # 100 new buildings (seeds 300-399), all policies
    python sim_gz/ai/bench_search.py --seeds 300-304 --plot 300

Metrics per policy (15 min mission budget): survivors confirmed (share and all-found rate), time to the first and
to every survivor, false confirmations (must be 0), unsafe steps (path cells that were really blocked: map
errors, must be ~0), floor-1 reached, explored share. Writes outputs/search/bench_report.{json,md} and plots.
As in the team's v3.1 simulator, each building is one trial and every rate comes with its Wilson 95 % interval;
a mission is a success when it found everyone, with no false confirmation and no unsafe step.
The sensor model is the measured one when the evaluation reports exist (see search_env.load_sensor_model).

--return-base: after the search (complete, or when the time left only just covers the way back) the robot drives
back to where it was put down, flying down first if upstairs (site_mission.SiteMission); adds the share of missions
back at the start within the budget and the time the way back took.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import OUT  # noqa: E402
from realism import TRIALS, wilson  # noqa: E402
from policies import AISearchPolicy, FrontierPolicy, FrontierScanPolicy  # noqa: E402
from search_env import BUDGET, SearchEnv, load_sensor_model  # noqa: E402
from site_mission import SiteMission  # noqa: E402

POLICIES = {"frontier": FrontierPolicy, "frontier_scan": FrontierScanPolicy, "ai_search": AISearchPolicy}
RUN = OUT / "search"


def run_episode(seed, policy_name, rng_seed=0, max_steps=600, recall_scale=1.0, pose_err=0.0, return_base=False):
    env = SearchEnv(seed, rng_seed, recall_scale=recall_scale, pose_err=pose_err)
    pol = POLICIES[policy_name]()
    mission = SiteMission(env, pol, log=lambda *m: None) if return_base else None
    steps = 0
    while env.t < BUDGET and steps < max_steps:
        if not (mission.step() if mission else pol.act(env)):
            break
        steps += 1
    s = env.score()
    s.update({"policy": policy_name, "decisions": steps})
    if mission:
        m = mission.summary(true_xy=(env.x + env.e[0], env.y + env.e[1]), base_r=0.6)
        s.update({k: m[k] for k in ("returned_to_base", "return_reason", "search_complete", "t_return_start",
                                    "t_home", "return_s", "final_floor")})
    return s, env


def parse_seeds(txt):
    out = []
    for part in txt.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default=f"300-{299 + TRIALS}", help="buildings, e.g. 300-399 or 300,305 (never used for training)")
    ap.add_argument("--policies", default="frontier,frontier_scan,ai_search")
    ap.add_argument("--recall-scale", type=float, default=1.0,
                    help="multiply detector recall (stress test for smoke / dust / darkness, e.g. 0.5)")
    ap.add_argument("--pose-err", type=float, default=0.0,
                    help="localisation error (m, typical size), e.g. 0.17 = LiDAR scan matching measured in Gazebo")
    ap.add_argument("--tag", default="", help="suffix for the report files, e.g. _smoke")
    ap.add_argument("--plot", type=int, default=None, help="seed whose trajectories are drawn (default: first)")
    ap.add_argument("--return-base", action="store_true", help="drive back to the start after the search (see above)")
    a = ap.parse_args()
    RUN.mkdir(parents=True, exist_ok=True)
    seeds = parse_seeds(a.seeds)
    names = a.policies.split(",")
    model = load_sensor_model()
    print("sensor model:", model["source"], "| detector recall", model["recall"], "| trav noise", model["trav_confusion"] is not None)
    rows, envs = [], {}
    for seed in seeds:
        for n in names:
            t0 = time.time()
            s, env = run_episode(seed, n, recall_scale=a.recall_scale, pose_err=a.pose_err, return_base=a.return_base)
            rows.append(s)
            if seed == (a.plot if a.plot is not None else seeds[0]):
                envs[n] = env
            print(f"s{seed} {n:9s}: found {s['found']}/{s['survivors']} (false {s['false_confirmations']}) "
                  f"times {[round(x) for x in s['find_times']]} | {s['time']:.0f}s mission, {s['distance']:.0f} m, "
                  f"floor1 {s['reached_floor1']}, unsafe {s['unsafe_steps']}"
                  + (f", back {s['returned_to_base']} ({s['return_reason']}, way back {s['return_s'] or 0:.0f}s)"
                     if a.return_base else "") + f" | {time.time() - t0:.1f}s", flush=True)
    rep = {"seeds": seeds, "budget_s": BUDGET, "recall_scale": a.recall_scale, "pose_err_m": a.pose_err, "sensor_model": model, "episodes": rows, "summary": {}}
    for n in names:
        R = [r for r in rows if r["policy"] == n]
        tot = sum(r["survivors"] for r in R)
        firsts = [r["find_times"][0] for r in R if r["find_times"]]
        nm = len(R)
        k_found = sum(r["found"] for r in R)
        k_all = sum(r["found"] == r["survivors"] for r in R)
        k_nofalse = sum(r["false_confirmations"] == 0 for r in R)
        k_safe = sum(r["unsafe_steps"] == 0 for r in R)
        k_ok = sum(r["found"] == r["survivors"] and r["false_confirmations"] == 0 and r["unsafe_steps"] == 0 for r in R)
        rep["summary"][n] = {
            "trials": nm,
            "success_rate": k_ok / max(nm, 1), "success_wilson95": wilson(k_ok, nm),
            "all_found_wilson95": wilson(k_all, nm),
            "found_share_wilson95": wilson(k_found, tot),      # survivors in one building are not independent
            "no_false_rate": k_nofalse / max(nm, 1), "no_false_wilson95": wilson(k_nofalse, nm),
            "no_unsafe_rate": k_safe / max(nm, 1), "no_unsafe_wilson95": wilson(k_safe, nm),
            "found_share": k_found / max(tot, 1),
            "all_found_rate": float(np.mean([r["found"] == r["survivors"] for r in R])),
            "median_time_first_s": float(np.median(firsts)) if firsts else None,
            "mean_find_time_s": float(np.mean([t for r in R for t in r["find_times"]])) if any(r["find_times"] for r in R) else None,
            "false_confirmations": int(sum(r["false_confirmations"] for r in R)),
            "unsafe_steps": int(sum(r["unsafe_steps"] for r in R)),
            "floor1_reached": float(np.mean([r["reached_floor1"] for r in R])),
            "explored_floor0": float(np.mean([r["explored_floor0"] for r in R])),
            "mean_distance_m": float(np.mean([r["distance"] for r in R]))}
        if a.return_base:
            k_back = sum(bool(r["returned_to_base"]) for r in R)
            back = [r["return_s"] for r in R if r["return_s"] is not None]
            rep["summary"][n].update({
                "returned_rate": k_back / max(nm, 1), "returned_wilson95": wilson(k_back, nm),
                "mean_return_s": float(np.mean(back)) if back else None,
                "max_return_s": float(np.max(back)) if back else None,
                "return_by_reserve": int(sum(r["return_reason"] is not None and r["return_reason"].startswith("battery")
                                             for r in R)),
                "success_and_back_rate": float(np.mean([r["found"] == r["survivors"] and r["false_confirmations"] == 0
                                                        and r["unsafe_steps"] == 0 and r["returned_to_base"] for r in R]))})
    (RUN / f"bench_report{a.tag}.json").write_text(json.dumps(rep, indent=1, default=float))
    L = [f"# Search benchmark: {len(seeds)} unseen buildings (1 trial each), {BUDGET / 60:.0f} min budget, detector recall x{a.recall_scale}"
         + (f", localisation error ~{a.pose_err * 100:.0f} cm" if a.pose_err else ""), "",
         "Rates with the Wilson 95 % interval [low-high]. Success = everyone found, 0 false confirmations, 0 unsafe steps.", "",
         "| policy | success | all found | survivors found | no false confirmation | no unsafe step | median time to first | mean find time | false conf. | unsafe steps | floor 1 reached |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]

    def ci(rate, w):
        return f"{rate:.0%} [{w[0]:.0%}-{w[1]:.0%}]"

    for n, s in rep["summary"].items():
        ft = f"{s['median_time_first_s']:.0f} s" if s["median_time_first_s"] is not None else "-"
        mt = f"{s['mean_find_time_s']:.0f} s" if s["mean_find_time_s"] is not None else "-"
        L.append(f"| {n} | {ci(s['success_rate'], s['success_wilson95'])} | {ci(s['all_found_rate'], s['all_found_wilson95'])} | "
                 f"{ci(s['found_share'], s['found_share_wilson95'])} | {ci(s['no_false_rate'], s['no_false_wilson95'])} | "
                 f"{ci(s['no_unsafe_rate'], s['no_unsafe_wilson95'])} | {ft} | {mt} | "
                 f"{s['false_confirmations']} | {s['unsafe_steps']} | {s['floor1_reached']:.0%} |")
    if a.return_base:
        L += ["", "Return to base (where it was put down, within 0.6 m, inside the 15 min budget):", "",
              "| policy | back at base | success and back | mean way back | longest way back | returns forced by the time reserve |",
              "|---|---|---|---|---|---|"]
        for n, s in rep["summary"].items():
            mr = f"{s['mean_return_s']:.0f} s" if s["mean_return_s"] is not None else "-"
            xr = f"{s['max_return_s']:.0f} s" if s["max_return_s"] is not None else "-"
            L.append(f"| {n} | {ci(s['returned_rate'], s['returned_wilson95'])} | {s['success_and_back_rate']:.0%} | "
                     f"{mr} | {xr} | {s['return_by_reserve']} |")
    (RUN / f"bench_report{a.tag}.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    plot(rows, names, envs, a.tag)
    print("->", RUN)


def plot(rows, names, envs, tag=""):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    col = {"frontier": "#aaaaaa", "frontier_scan": "#eb6834", "ai_search": "#2a78d6"}
    t = np.linspace(0, BUDGET, 200)
    fig, ax = plt.subplots(figsize=(7, 4))
    for n in names:
        R = [r for r in rows if r["policy"] == n]
        tot = sum(r["survivors"] for r in R)
        found = [sum(sum(ft <= x for ft in r["find_times"]) for r in R) / max(tot, 1) for x in t]
        ax.plot(t / 60, found, lw=2.2, color=col.get(n), label=n)
    ax.set_xlabel("Mission time (min)")
    ax.set_ylabel("Survivors confirmed (share)")
    ax.set_ylim(0, 1)
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False)
    fig.savefig(RUN / f"found_vs_time{tag}.png", dpi=150, bbox_inches="tight")

    if not envs:
        return
    cmap = ListedColormap(["#ffffff", "#e9efe6", "#f2c14e", "#555555", "#d1495b"])
    fig, ax = plt.subplots(2, len(envs), figsize=(8 * len(envs), 7), squeeze=False)
    for c, (n, env) in enumerate(envs.items()):
        for f in (0, 1):
            a = ax[f, c]
            a.imshow((env.known[f] + 1).T, origin="lower", cmap=cmap, vmin=0, vmax=4,
                     extent=[env.x0, env.x0 + env.nx * 0.1, env.y0, env.y0 + env.ny * 0.1])
            tr = np.array([(x, y) for fl, x, y, _ in env.trail if fl == f])
            if len(tr):
                a.plot(tr[:, 0], tr[:, 1], color=col.get(n), lw=1.4)
            for q in env.people:
                if q["floor"] == f:
                    a.plot(q["x"], q["y"], "*", ms=14, color="#d1495b", mec="k")
            for k in env.tracks:
                if k.floor == f and k.confirmed:
                    a.plot(*k.pos, "o", ms=12, mfc="none", mec="#1b9e3e", mew=2.5)
            ix0, ix1, iy0, iy1 = env.truth["interior"]
            a.set_xlim(ix0 - 4, ix1 + 1)
            a.set_ylim(iy0 - 1, iy1 + 1)
            s = env.score()
            a.set_title(f"{n}, floor {f}: robot map, path; survivors (red *), confirmed (green o) - found {s['found']}/{s['survivors']}", fontsize=9)
    fig.savefig(RUN / f"trajectories_s{env.seed}{tag}.png", dpi=110, bbox_inches="tight")


if __name__ == "__main__":
    main()
