#!/usr/bin/env python3
"""Benchmark the planner's OMPL algorithms on the generated test scenes.

    python3 tests/test_planning/benchmark_planners.py [--config configs.yaml]

All settings are in the "benchmark:" section of configs.yaml.

For every start/goal case in cases.csv (made by generate_scenes.py), every algorithm
and every run, it calls the planner offline:

    build/applications/planner/planner --model <scene> --start <j1..j6> --goal <j1..j6>
        --algorithm <A> [--attempts N] [--timeout S] [--margin MM]

and reads its printed result. OMPL's own settings are never changed; attempts,
timeout and margin are passed only if set, so otherwise the planner's defaults
(8 attempts, 2 s, 10 mm) apply.

Writes to the results folder (default results_<date_time>/ next to this script):
  runs.csv        one row per run: success, times, path, clearance, waypoints
  summary.csv     one row per scene, start, goal and algorithm: success rate, time
                  statistics, number of distinct trajectories, path statistics
  algorithms.csv  one row per algorithm, over everything
  benchmark_config.yaml  the settings used (plot_results.py reads it)

Success: the planner solved it and the last waypoint is within goal_tolerance_deg
of the goal in every joint. Distinct trajectories: successful paths are resampled
to resample_points points evenly spaced along their joint-space length; two paths
are the same when no joint differs by more than trajectory_tolerance_deg anywhere.

Needs: pip install numpy pyyaml
"""
import csv
import datetime
import json
import math
import re
import statistics
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from planning_config import load_section, path, save_section

ALGORITHMS = ["RRTConnect", "RRT", "RRTstar", "PRM", "KPIECE1", "BKPIECE1"]

DEFAULTS = {
    "runs": 10, "algorithms": list(ALGORITHMS), "attempts": None, "timeout_s": None, "margin_mm": None,
    "goal_tolerance_deg": 1.0, "trajectory_tolerance_deg": 10.0, "resample_points": 50,
    "skip_direct_free": False, "scenes": None, "max_goals_per_scene": None, "max_starts_per_scene": None,
    "data_dir": "planning_data", "planner": None, "output_dir": None, "process_timeout_s": 120,
}

RE_PLANNED = re.compile(r"^planned\s+(\d+) waypoints, best of (\d+) paths in ([\d.]+) s, joint travel ([\d.]+) deg")
RE_WAYPOINT = re.compile(r"^\s+\d+\s+\[(.*)\]\s*$")
RE_TIMED = re.compile(r"^timed\s+([\d.]+) s, (\d+) points")
RE_CLEAR = re.compile(r"^clear\s+closest approach (-?[\d.]+) mm")

KEY = ["scene_id", "scene_file", "start_id", "goal_id", "algorithm"]
RUN_FIELDS = KEY + ["run", "exit_code", "solved", "success", "final_error_deg", "search_time_s", "wall_time_s",
                    "straight_line", "direct_free", "attempts_used", "n_waypoints", "joint_travel_deg",
                    "duration_s", "min_clearance_mm", "message", "waypoints_deg"]


# ---------------------------------------------------------------- locations and inputs
def project_root(start):
    for d in (start, *start.parents):
        if (d / "build").is_dir() and ((d / "library").is_dir() or (d / "libraries").is_dir()):
            return d
    return None


def find_planner(given, root):
    if given:
        p = given
    else:
        cands = [root / "build/applications/planner/planner", root / "build/planner/planner"] if root else []
        p = next((c for c in cands if c.is_file()), cands[0] if cands else None)
    if p is None or not p.is_file():
        sys.exit(f"planner executable not found ({p}); build it or set benchmark.planner")
    return p


def find_models_dir(data_dir, root):
    gen = data_dir / "generation_config.yaml"
    if gen.is_file():
        import yaml
        d = (yaml.safe_load(gen.read_text()) or {}).get("models_dir")
        if d and Path(d).is_dir():
            return Path(d)
    for sub in ("library/models", "libraries/models"):
        if root and (root / sub).is_dir():
            return root / sub
    sys.exit(f"can't find the models folder (no models_dir in {gen})")


def read_cases(file):
    with open(file, newline="") as f:
        rows = list(csv.DictReader(f))
    need = ["scene_id", "scene_file", "start_id", "goal_id"] + \
           [f"{w}_j{i}_deg" for w in ("start", "goal") for i in range(1, 7)]
    if rows and [h for h in need if h not in rows[0]]:
        sys.exit(f"{file} lacks columns {[h for h in need if h not in rows[0]]}: regenerate it")
    return [{"scene_id": int(r["scene_id"]), "scene_file": r["scene_file"],
             "start_id": int(r["start_id"]), "goal_id": int(r["goal_id"]),
             "start": np.array([float(r[f"start_j{i}_deg"]) for i in range(1, 7)]),
             "goal": np.array([float(r[f"goal_j{i}_deg"]) for i in range(1, 7)]),
             "straight_blocked": str(r.get("straight_move_collides", "")).lower() == "yes"} for r in rows]


# ---------------------------------------------------------------- one planner run
def parse_output(text):
    """Pull the result out of the planner's printed report."""
    res = {"solved": False, "straight_line": False, "direct_free": None, "attempts_used": None,
           "search_time_s": None, "waypoints": [], "duration_s": None, "min_clearance_mm": None, "message": ""}
    in_path = False
    for line in text.splitlines():
        if line.startswith("direct"):
            res["direct_free"] = "free" in line.split(None, 1)[1][:10]
        m = RE_PLANNED.match(line)
        if m:
            res.update(solved=True, attempts_used=int(m[2]), search_time_s=float(m[3]))
            in_path = True
            continue
        if line.startswith("planned") and "straight line" in line:
            res.update(solved=True, straight_line=True, attempts_used=0, search_time_s=0.0)
            in_path = True
            continue
        if in_path:
            m = RE_WAYPOINT.match(line)
            if m:
                res["waypoints"].append([float(v) for v in m[1].split(",")])
                continue
            in_path = False
        m = RE_TIMED.match(line)
        if m:
            res["duration_s"] = float(m[1])
        m = RE_CLEAR.match(line)
        if m:
            res["min_clearance_mm"] = float(m[1])
        if line.startswith("FAILED"):
            res["solved"] = False
            res["message"] = line[len("FAILED"):].strip()
        if line.startswith("error:"):
            res["message"] = line[len("error:"):].strip()
    return res


def run_planner(planner, scene, start, goal, algorithm, cfg, cwd):
    cmd = [str(planner), "--model", str(scene), "--start", *[f"{v:.4f}" for v in start],
           "--goal", *[f"{v:.4f}" for v in goal], "--algorithm", algorithm]
    if cfg.attempts is not None:
        cmd += ["--attempts", str(cfg.attempts)]
    if cfg.timeout_s is not None:
        cmd += ["--timeout", str(cfg.timeout_s)]
    if cfg.margin_mm is not None:
        cmd += ["--margin", str(cfg.margin_mm)]
    t0 = time.perf_counter()
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, cwd=cwd, timeout=cfg.process_timeout_s,
                           stdin=subprocess.DEVNULL)
        code, out = p.returncode, p.stdout + "\n" + p.stderr
    except subprocess.TimeoutExpired as e:
        code, out = -1, e.stdout if isinstance(e.stdout, str) else ""
        out += f"\nerror: the planner process took longer than {cfg.process_timeout_s} s"
    wall = time.perf_counter() - t0
    res = parse_output(out)
    if code != 0:
        res["solved"] = False
        if not res["message"]:
            tail = [l for l in out.strip().splitlines() if l.strip()]
            res["message"] = tail[-1] if tail else f"exit code {code}"
    res["exit_code"], res["wall_time_s"] = code, wall
    return res, cmd


# ---------------------------------------------------------------- path comparison
def resample(wps, n):
    """n points evenly spaced along the path's joint-space length."""
    w = np.asarray(wps, float)
    if len(w) == 1:
        return np.repeat(w, n, axis=0)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(w, axis=0), axis=1))])
    if s[-1] == 0:
        return np.repeat(w[:1], n, axis=0)
    t = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(t, s, w[:, j]) for j in range(w.shape[1])], axis=1)


def cluster_paths(paths, tol_deg, n):
    """Greedy grouping: a path joins the first group whose representative it stays within tol of."""
    reps, sizes = [], []
    for p in paths:
        r = resample(p, n)
        for i, rep in enumerate(reps):
            if np.max(np.abs(r - rep)) <= tol_deg:
                sizes[i] += 1
                break
        else:
            reps.append(r)
            sizes.append(1)
    return sizes


# ---------------------------------------------------------------- statistics
def stats(values):
    v = [x for x in values if x is not None and not (isinstance(x, float) and math.isnan(x))]
    if not v:
        return {"mean": "", "median": "", "std": "", "min": "", "max": ""}
    return {"mean": statistics.fmean(v), "median": statistics.median(v),
            "std": statistics.stdev(v) if len(v) > 1 else 0.0, "min": min(v), "max": max(v)}


def fmt(x, nd=4):
    return round(x, nd) if isinstance(x, float) else x


def summarize(group, cfg, searched_only_times=False, clusters=True):
    """Summary of a list of runs. searched_only_times: search-time statistics only from
    runs where an algorithm ran (not the planner's straight-line shortcut)."""
    n = len(group)
    ok = [r for r in group if r["success"]]
    row = {"runs": n,
           "solved_rate": fmt(sum(r["solved"] for r in group) / n) if n else "",
           "success_rate": fmt(len(ok) / n) if n else ""}
    if clusters:
        sizes = cluster_paths([json.loads(r["waypoints_deg"]) for r in ok],
                              cfg.trajectory_tolerance_deg, cfg.resample_points)
        row["unique_trajectories"] = len(sizes)
        row["trajectory_cluster_sizes"] = " ".join(map(str, sorted(sizes, reverse=True)))
    timed = [r for r in ok if not (searched_only_times and r["straight_line"])]
    for key, vals in [("search_time_s", [r["search_time_s"] for r in timed]),
                      ("wall_time_s", [r["wall_time_s"] for r in group])]:
        for k, v in stats(vals).items():
            row[f"{key}_{k}"] = fmt(v)
    for key in ("joint_travel_deg", "n_waypoints", "duration_s", "min_clearance_mm"):
        s = stats([r[key] for r in ok])
        row[f"{key}_mean"] = fmt(s["mean"])
        if key in ("joint_travel_deg", "min_clearance_mm"):
            row[f"{key}_min"] = fmt(s["min"])
    row["straight_line_runs"] = sum(1 for r in group if r["straight_line"])
    fails = {}
    for r in group:
        if not r["success"] and r["message"]:
            fails[r["message"]] = fails.get(r["message"], 0) + 1
    row["failure_reasons"] = "; ".join(f"{k} (x{v})" for k, v in sorted(fails.items(), key=lambda kv: -kv[1]))
    return row


def write_csv(file, rows, first_fields):
    fields = list(first_fields) + [k for k in (rows[0] if rows else {}) if k not in first_fields]
    with open(file, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def check_config(c):
    if not isinstance(c.runs, int) or c.runs < 1:
        sys.exit(f"benchmark.runs must be a whole number >= 1 (is {c.runs!r})")
    if not c.algorithms:
        sys.exit("benchmark.algorithms is empty")
    unknown = [a for a in c.algorithms if a not in ALGORITHMS]
    if unknown:
        print(f"note: {unknown} are not in the planner's documented list {ALGORITHMS}; trying anyway")
    for key in ("goal_tolerance_deg", "trajectory_tolerance_deg"):
        if c[key] <= 0:
            sys.exit(f"benchmark.{key} must be > 0")


# ---------------------------------------------------------------- main
def main():
    cfg, base_dir = load_section("benchmark", DEFAULTS, __doc__)
    check_config(cfg)
    here = Path(__file__).resolve().parent
    root = project_root(here) or project_root(Path.cwd())
    data_dir = path(cfg.data_dir, base_dir)
    cases_file = data_dir / "cases.csv"
    if not cases_file.is_file():
        sys.exit(f"{cases_file} not found: run generate_scenes.py first (or fix benchmark.data_dir)")
    planner = find_planner(path(cfg.planner, base_dir), root)
    models = find_models_dir(data_dir, root)
    out_dir = path(cfg.output_dir, base_dir) or base_dir / f"results_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    out_dir.mkdir(parents=True, exist_ok=True)
    cwd = root or Path.cwd()

    cases = read_cases(cases_file)
    if cfg.scenes is not None:
        wanted = {int(s) for s in cfg.scenes}
        cases = [c for c in cases if c["scene_id"] in wanted]
    if cfg.max_goals_per_scene is not None:
        cases = [c for c in cases if c["goal_id"] < cfg.max_goals_per_scene]
    if cfg.max_starts_per_scene is not None:
        cases = [c for c in cases if c["start_id"] < cfg.max_starts_per_scene]
    if cfg.skip_direct_free:
        cases = [c for c in cases if c["straight_blocked"]]
    for c in cases:
        c["scene_path"] = models / c["scene_file"]
    missing = sorted({c["scene_file"] for c in cases if not c["scene_path"].is_file()})
    if missing:
        sys.exit(f"scene files missing in {models}: {missing[:5]}{' ...' if len(missing) > 5 else ''}")
    if not cases:
        sys.exit("no start/goal cases to run (check the subset settings)")

    total = len(cases) * len(cfg.algorithms) * cfg.runs
    print(f"config   {cfg._config_file}\nplanner  {planner}\nscenes   {models}\ncases    {cases_file} "
          f"({len(cases)} start/goal cases in {len({c['scene_id'] for c in cases})} scenes)\n"
          f"runs     {len(cfg.algorithms)} algorithms x {cfg.runs} runs = {total} planner calls\n"
          f"options  attempts {cfg.attempts if cfg.attempts is not None else 'default (8)'}, "
          f"timeout {cfg.timeout_s if cfg.timeout_s is not None else 'default (2 s)'}, "
          f"goal tol {cfg.goal_tolerance_deg} deg, trajectory tol {cfg.trajectory_tolerance_deg} deg\n"
          f"output   {out_dir}\n")
    used = dict(cfg)
    used.update(planner=str(planner), models_dir=str(models), data_dir=str(data_dir),
                started=str(datetime.datetime.now().replace(microsecond=0)))
    save_section(used, out_dir / "benchmark_config.yaml")

    all_runs, k, t_start = [], 0, time.perf_counter()
    with open(out_dir / "runs.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=RUN_FIELDS)
        writer.writeheader()
        try:
            for c in cases:
                for alg in cfg.algorithms:
                    for run in range(cfg.runs):
                        k += 1
                        res, cmd = run_planner(planner, c["scene_path"], c["start"], c["goal"], alg, cfg, cwd)
                        wps = res["waypoints"]
                        err = float(np.max(np.abs(np.array(wps[-1]) - c["goal"]))) if wps else None
                        success = bool(res["solved"] and err is not None and err <= cfg.goal_tolerance_deg)
                        if res["solved"] and not success and not res["message"]:
                            res["message"] = (f"path ends {err:.2f} deg from the goal" if err is not None
                                              else "solved but no waypoints printed")
                        row = {"scene_id": c["scene_id"], "scene_file": c["scene_file"],
                               "start_id": c["start_id"], "goal_id": c["goal_id"], "algorithm": alg,
                               "run": run, "exit_code": res["exit_code"], "solved": res["solved"],
                               "success": success, "final_error_deg": fmt(err),
                               "search_time_s": res["search_time_s"], "wall_time_s": fmt(res["wall_time_s"]),
                               "straight_line": res["straight_line"], "direct_free": res["direct_free"],
                               "attempts_used": res["attempts_used"], "n_waypoints": len(wps) if wps else None,
                               "joint_travel_deg": fmt(float(np.abs(np.diff(np.array(wps), axis=0)).sum()), 2)
                               if len(wps) > 1 else None,
                               "duration_s": res["duration_s"], "min_clearance_mm": res["min_clearance_mm"],
                               "message": res["message"], "waypoints_deg": json.dumps(wps)}
                        writer.writerow(row)
                        f.flush()
                        all_runs.append(row)
                        if k == 1 and res["exit_code"] not in (0, 2):
                            print("first run failed, command was:\n  " + " ".join(cmd) +
                                  f"\n  -> {res['message']}\n")
                        eta = (time.perf_counter() - t_start) / k * (total - k)
                        t_txt = f"{res['search_time_s']:.3f} s" if res["search_time_s"] is not None else "-"
                        print(f"[{k:>5}/{total}] scene {c['scene_id']:03d} start {c['start_id']} goal "
                              f"{c['goal_id']:>2} {alg:<10} run {run:>2}: {'ok  ' if success else 'FAIL'} "
                              f"{t_txt:>9}  (eta {eta / 60:.0f} min)" + ("" if success else f"  {res['message'][:60]}"))
        except KeyboardInterrupt:
            print("\ninterrupted: writing the summary of the runs so far")

    # Summaries.
    groups = {}
    for r in all_runs:
        groups.setdefault(tuple(r[k] for k in KEY), []).append(r)
    summary = [{**dict(zip(KEY, key)), "direct_free": g[0]["direct_free"], **summarize(g, cfg)}
               for key, g in groups.items()]
    write_csv(out_dir / "summary.csv", summary, KEY)

    per_alg = []
    for alg in cfg.algorithms:
        g = [r for r in all_runs if r["algorithm"] == alg]
        rows = [r for r in summary if r["algorithm"] == alg]
        if not g:
            continue
        per_alg.append({"algorithm": alg, "cases": len(rows),
                        "mean_success_rate": fmt(statistics.fmean(r["success_rate"] for r in rows)),
                        "mean_unique_trajectories": fmt(statistics.fmean(r["unique_trajectories"] for r in rows)),
                        **{k: v for k, v in summarize(g, cfg, searched_only_times=True, clusters=False).items()
                           if k != "failure_reasons"}})
    write_csv(out_dir / "algorithms.csv", per_alg, ["algorithm", "cases"])

    print("\nper algorithm (search time: runs that searched, not the straight-line shortcut;"
          " unique paths: mean per case)")
    print(f"{'algorithm':<11} {'success':>8} {'search s (median)':>18} {'unique paths':>13} {'travel deg':>11}")
    for r in per_alg:
        med, travel = r["search_time_s_median"], r["joint_travel_deg_mean"]
        med_txt = f"{med:.3f}" if med != "" else "-"
        travel_txt = f"{travel:.0f}" if travel != "" else "-"
        print(f"{r['algorithm']:<11} {r['mean_success_rate'] * 100:>7.1f}% {med_txt:>18} "
              f"{r['mean_unique_trajectories']:>13.2f} {travel_txt:>11}")
    print(f"\nresults in {out_dir}\nplot them with: python3 {Path(__file__).parent / 'plot_results.py'}")


if __name__ == "__main__":
    main()
