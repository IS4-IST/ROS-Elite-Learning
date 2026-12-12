#!/usr/bin/env python3
"""Charts from a benchmark_planners.py run.

    python3 tests/test_planning/plot_results.py [--config configs.yaml]

All settings are in the "plots:" section of configs.yaml. It reads runs.csv,
summary.csv and benchmark_config.yaml from the results folder (and scenes.csv from
the scene data, for obstacle counts) and saves these charts:

  success_rate          success rate per algorithm, all cases vs cases that need planning
  search_time           distribution of search time per algorithm (log scale)
  time_vs_success       median search time against success rate: the trade-off
  unique_trajectories   how many distinct paths each algorithm finds per case
  path_quality          joint travel, trajectory duration and closest approach
  success_by_obstacles  success rate against the number of obstacles in the scene
  success_by_scene      success rate per scene and algorithm (heatmap)
  failure_reasons       why runs failed, per algorithm

"Cases that need planning" are start/goal pairs whose straight joint move collides:
there the algorithm actually runs. Where the straight move is free the planner
returns the straight line without searching, so those cases say nothing about the
algorithm; they are left out of most charts and the titles say so.

Needs: pip install matplotlib numpy pyyaml
"""
import csv
import re
import statistics
import sys
from pathlib import Path

import numpy as np

from planning_config import load_section, path

DEFAULTS = {"results_dir": None, "output_dir": None, "formats": ["png"], "dpi": 150, "show": False}

# Colours: a validated categorical order (fixed, never cycled), one blue ramp for
# magnitude, and text/grid inks that stay neutral.
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
BLUE_RAMP = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]
TEXT, TEXT_2, GRID, SURFACE = "#191919", "#666666", "#e3e3e3", "#ffffff"


# ---------------------------------------------------------------- inputs
def newest_results(base):
    found = sorted((p for p in base.glob("results_*") if (p / "runs.csv").is_file()),
                   key=lambda p: p.stat().st_mtime)
    if not found:
        sys.exit(f"no results_* folder with runs.csv in {base}: run benchmark_planners.py or set plots.results_dir")
    return found[-1]


def read_csv(file):
    with open(file, newline="") as f:
        return list(csv.DictReader(f))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def truthy(v):
    return str(v).strip().lower() in ("true", "yes", "1")


# ---------------------------------------------------------------- styling
def setup_matplotlib(show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "figure.facecolor": SURFACE, "axes.facecolor": SURFACE, "savefig.facecolor": SURFACE,
        "font.size": 10, "axes.titlesize": 12, "axes.titleweight": "bold", "axes.titlelocation": "left",
        "axes.titlepad": 24, "axes.labelcolor": TEXT_2, "axes.edgecolor": GRID, "axes.linewidth": 0.8,
        "text.color": TEXT, "xtick.color": TEXT_2, "ytick.color": TEXT_2,
        "xtick.major.size": 0, "ytick.major.size": 0, "axes.grid": True, "grid.color": GRID,
        "grid.linewidth": 0.6, "axes.axisbelow": True, "axes.spines.top": False,
        "axes.spines.right": False, "legend.frameon": False, "legend.fontsize": 9,
    })
    return plt


def subtitle(ax, text):
    ax.text(0, 1.015, text, transform=ax.transAxes, fontsize=9, color=TEXT_2, va="bottom")


def spread(values, gap):
    """Nudge label positions apart so neighbours are at least `gap` apart (keeps order)."""
    order = sorted(range(len(values)), key=lambda i: values[i])
    out = list(values)
    for a, b in zip(order, order[1:]):
        if out[b] - out[a] < gap:
            out[b] = out[a] + gap
    return out


def save(plt, fig, out_dir, name, cfg, saved):
    fig.tight_layout()
    for fmt in cfg.formats:
        f = out_dir / f"{name}.{fmt}"
        fig.savefig(f, dpi=cfg.dpi, bbox_inches="tight")
        saved.append(f)
    if not cfg.show:
        plt.close(fig)


def boxes(ax, data, labels, color, log=False):
    """Box plot with thin marks; empty groups are shown as a gap labelled 'no data'."""
    pos = np.arange(len(data))
    filled = [(p, d) for p, d in zip(pos, data) if len(d)]
    if filled:
        bp = ax.boxplot([d for _, d in filled], positions=[p for p, _ in filled], widths=0.5,
                        patch_artist=True, showfliers=True, medianprops={"color": TEXT, "linewidth": 1.5},
                        boxprops={"facecolor": color + "55", "edgecolor": color, "linewidth": 1},
                        whiskerprops={"color": color, "linewidth": 1}, capprops={"color": color, "linewidth": 1},
                        flierprops={"marker": "o", "markersize": 3, "markerfacecolor": color,
                                    "markeredgecolor": "none", "alpha": 0.5})
    for p, d in zip(pos, data):
        if not len(d):
            ax.text(p, 0.5, "no data", transform=ax.get_xaxis_transform(), ha="center", color=TEXT_2, fontsize=8)
    ax.set_xticks(pos, labels)
    if log:
        ax.set_yscale("log")
    ax.grid(axis="x", visible=False)


# ---------------------------------------------------------------- main
def main():
    cfg, base_dir = load_section("plots", DEFAULTS, __doc__)
    results = path(cfg.results_dir, base_dir) or newest_results(base_dir)
    for f in ("runs.csv", "summary.csv"):
        if not (results / f).is_file():
            sys.exit(f"{results / f} not found")
    out_dir = path(cfg.output_dir, base_dir) or results / "plots"
    out_dir.mkdir(parents=True, exist_ok=True)
    plt = setup_matplotlib(cfg.show)

    runs, summary = read_csv(results / "runs.csv"), read_csv(results / "summary.csv")
    bench = {}
    if (results / "benchmark_config.yaml").is_file():
        import yaml
        bench = yaml.safe_load((results / "benchmark_config.yaml").read_text()) or {}
    algs = [a for a in bench.get("algorithms", []) if any(r["algorithm"] == a for r in runs)]
    algs += sorted({r["algorithm"] for r in runs} - set(algs))
    timeout = bench.get("timeout_s") or 2.0
    margin = bench.get("margin_mm") or 10.0
    n_obstacles = {}
    data_dir = Path(bench["data_dir"]) if bench.get("data_dir") else None
    if data_dir and (data_dir / "scenes.csv").is_file():
        n_obstacles = {int(r["scene_id"]): int(r["n_obstacles"]) for r in read_csv(data_dir / "scenes.csv")}

    for r in runs:
        r["success"], r["solved"] = truthy(r["success"]), truthy(r["solved"])
        r["straight_line"] = truthy(r["straight_line"])
        r["needs_planning"] = not truthy(r["direct_free"])
        r["scene_id"] = int(r["scene_id"])
    for s in summary:
        s["needs_planning"] = not truthy(s["direct_free"])
        s["scene_id"] = int(s["scene_id"])
    hard_runs = [r for r in runs if r["needs_planning"]]
    hard_cases = [s for s in summary if s["needs_planning"]]
    n_cases = len({(s["scene_id"], s["start_id"], s["goal_id"]) for s in summary})
    n_hard = len({(s["scene_id"], s["start_id"], s["goal_id"]) for s in hard_cases})
    per_case_runs = int(bench.get("runs") or 0) or "?"
    print(f"results  {results}\ncharts   {out_dir}\ndata     {len(runs)} runs, {n_cases} cases "
          f"({n_hard} need planning), {len(algs)} algorithms")
    saved = []

    def rate(rows):
        return sum(r["success"] for r in rows) / len(rows) if rows else float("nan")

    # 1. Success rate: all cases vs cases that need planning.
    fig, ax = plt.subplots(figsize=(8, 4.2))
    x = np.arange(len(algs))
    w = 0.38
    for i, (label, rows) in enumerate([("all cases", runs), ("cases that need planning", hard_runs)]):
        vals = [rate([r for r in rows if r["algorithm"] == a]) * 100 for a in algs]
        bars = ax.bar(x + (i - 0.5) * (w + 0.02), vals, w, color=SERIES[i], label=label)
        for b, v in zip(bars, vals):
            if not np.isnan(v):
                ax.text(b.get_x() + b.get_width() / 2, v + 1.5, f"{v:.0f}", ha="center", fontsize=8, color=TEXT)
    ax.set_xticks(x, algs)
    ax.set_ylim(0, 110)
    ax.set_yticks(range(0, 101, 20))
    ax.set_ylabel("success rate (%)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left", bbox_to_anchor=(0, -0.1), ncol=2)
    ax.set_title("Success rate per algorithm")
    subtitle(ax, f"{n_cases} start/goal cases ({n_hard} need planning) x {per_case_runs} runs; "
                 f"success = path ends within {bench.get('goal_tolerance_deg', 1)} deg of the goal")
    save(plt, fig, out_dir, "success_rate", cfg, saved)

    # 2. Search time distribution (successful runs that actually searched).
    searched = [r for r in runs if r["success"] and not r["straight_line"] and num(r["search_time_s"])]
    fig, ax = plt.subplots(figsize=(8, 4.2))
    data = [[num(r["search_time_s"]) for r in searched if r["algorithm"] == a] for a in algs]
    boxes(ax, data, algs, SERIES[0], log=True)
    ax.axhline(timeout, color=TEXT_2, linewidth=1, linestyle="--")
    ax.text(len(algs) - 0.5, timeout, f" timeout {timeout:g} s", va="bottom", ha="right", fontsize=8, color=TEXT_2)
    ax.set_ylabel("search time (s, log scale)")
    ax.set_title("Search time per algorithm")
    subtitle(ax, "successful runs that searched (straight-line results left out); "
                 "box = middle half, line = median")
    save(plt, fig, out_dir, "search_time", cfg, saved)

    # 3. Trade-off: median search time vs success rate (cases that need planning).
    fig, ax = plt.subplots(figsize=(7, 4.6))
    pts = []
    for a in algs:
        t = [num(r["search_time_s"]) for r in searched if r["algorithm"] == a and r["needs_planning"]]
        s = rate([r for r in hard_runs if r["algorithm"] == a])
        if t and not np.isnan(s):
            pts.append((a, statistics.median(t), s * 100))
    for a, t, s in pts:
        ax.scatter(t, s, s=70, color=SERIES[0], edgecolor=SURFACE, linewidth=2, zorder=3)
        ax.annotate(a, (t, s), textcoords="offset points", xytext=(7, 4), fontsize=9, color=TEXT)
    if pts:
        ax.set_xscale("log")
        lo, hi = min(p[1] for p in pts), max(p[1] for p in pts)
        ax.set_xlim(lo / 2, hi * 3)
    ax.set_ylim(min([p[2] for p in pts] + [100]) - 10, 105)
    ax.set_xlabel("median search time (s, log scale)  ->  slower")
    ax.set_ylabel("success rate (%)")
    ax.set_title("Speed against reliability")
    subtitle(ax, "cases that need planning; best = top left")
    save(plt, fig, out_dir, "time_vs_success", cfg, saved)

    # 4. Unique trajectories per case.
    fig, ax = plt.subplots(figsize=(8, 4.2))
    data = [[num(s["unique_trajectories"]) for s in hard_cases if s["algorithm"] == a and num(s["success_rate"])]
            for a in algs]
    means = [statistics.fmean(d) if d else float("nan") for d in data]
    bars = ax.bar(x, means, 0.55, color=SERIES[0])
    for i, d in enumerate(data):
        if d:
            jitter = np.random.default_rng(i).uniform(-0.18, 0.18, len(d))
            ax.scatter(i + jitter, d, s=10, color=TEXT_2, alpha=0.35, linewidth=0, zorder=3)
    for b, v in zip(bars, means):
        if not np.isnan(v):
            ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.1f}", ha="center", va="bottom", fontsize=8, color=TEXT)
    ax.set_xticks(x, algs)
    ax.set_ylabel(f"distinct paths per case (of {per_case_runs} runs)")
    ax.grid(axis="x", visible=False)
    ax.set_title("How many different paths each algorithm finds")
    subtitle(ax, f"bar = mean over cases that need planning, dots = individual cases; paths within "
                 f"{bench.get('trajectory_tolerance_deg', 10)} deg count as one")
    save(plt, fig, out_dir, "unique_trajectories", cfg, saved)

    # 5. Path quality: three small panels.
    ok_hard = [r for r in hard_runs if r["success"]]
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6))
    for ax, (key, label, ref) in zip(axes, [("joint_travel_deg", "joint travel (deg)", None),
                                            ("duration_s", "trajectory duration (s)", None),
                                            ("min_clearance_mm", "closest approach (mm)", margin)]):
        data = [[num(r[key]) for r in ok_hard if r["algorithm"] == a and num(r[key]) is not None] for a in algs]
        boxes(ax, data, algs, SERIES[0])
        ax.set_title(label, fontsize=10, fontweight="normal", color=TEXT, pad=8)
        plt.setp(ax.get_xticklabels(), rotation=35, ha="right", rotation_mode="anchor")
        if ref is not None:
            ax.axhline(ref, color=TEXT_2, linewidth=1, linestyle="--")
            ax.text(len(algs) - 0.5, ref, f" margin {ref:g} mm", va="bottom", ha="right", fontsize=8, color=TEXT_2)
    fig.suptitle("Path quality", x=0.01, y=1.04, ha="left", fontsize=12, fontweight="bold")
    fig.text(0.01, 0.975, "successful runs on cases that need planning; lower travel and duration is better, "
                          "closest approach must stay above the margin", fontsize=9, color=TEXT_2, ha="left")
    save(plt, fig, out_dir, "path_quality", cfg, saved)

    # 6. Success rate against obstacle count.
    if n_obstacles:
        fig, ax = plt.subplots(figsize=(8, 4.4))
        counts = sorted(set(n_obstacles.values()))
        ends = []
        for i, a in enumerate(algs):
            ys = [rate([r for r in hard_runs if r["algorithm"] == a and n_obstacles.get(r["scene_id"]) == c]) * 100
                  for c in counts]
            color = SERIES[i] if i < len(SERIES) else TEXT_2     # fixed order; a 9th+ series goes grey
            ax.plot(counts, ys, color=color, linewidth=2, marker="o", markersize=6,
                    markeredgecolor=SURFACE, markeredgewidth=1.5, label=a)
            last = [(c, y) for c, y in zip(counts, ys) if not np.isnan(y)]
            if last:
                ends.append((a, last[-1][0], last[-1][1]))
        for (a, cx, _), ly in zip(ends, spread([e[2] for e in ends], 4.5)):
            ax.text(cx + 0.12, ly, a, va="center", fontsize=8, color=TEXT)
        ax.set_xticks(counts)
        ax.set_xlim(min(counts) - 0.3, max(counts) + 0.9)
        ax.set_ylim(-5, 105)
        ax.set_xlabel("obstacles in the scene")
        ax.set_ylabel("success rate (%)")
        ax.legend(loc="upper left", bbox_to_anchor=(0, -0.13), ncol=min(6, len(algs)))
        ax.set_title("Success rate against clutter")
        subtitle(ax, "cases that need planning, grouped by the scene's number of obstacles")
        save(plt, fig, out_dir, "success_by_obstacles", cfg, saved)
    else:
        print("note: scenes.csv not found, skipping success_by_obstacles")

    # 7. Heatmap: success per scene and algorithm.
    from matplotlib.colors import LinearSegmentedColormap
    scenes = sorted({r["scene_id"] for r in runs})
    grid = np.array([[rate([r for r in runs if r["scene_id"] == s and r["algorithm"] == a]) * 100 for a in algs]
                     for s in scenes])
    fig, ax = plt.subplots(figsize=(1.1 * len(algs) + 2.5, 0.38 * len(scenes) + 1.8))
    cmap = LinearSegmentedColormap.from_list("blues", BLUE_RAMP)
    im = ax.imshow(grid, cmap=cmap, vmin=0, vmax=100, aspect="auto")
    for i in range(len(scenes)):
        for j in range(len(algs)):
            v = grid[i, j]
            if not np.isnan(v):
                ax.text(j, i, f"{v:.0f}", ha="center", va="center", fontsize=8,
                        color=SURFACE if v > 55 else TEXT)
    ax.set_xticks(range(len(algs)), algs, rotation=30, ha="right")
    ax.set_yticks(range(len(scenes)), [f"scene {s:03d}" + (f" ({n_obstacles[s]} obst.)" if s in n_obstacles else "")
                                       for s in scenes])
    ax.grid(False)
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_xticks(np.arange(len(algs) + 1) - 0.5, minor=True)
    ax.set_yticks(np.arange(len(scenes) + 1) - 0.5, minor=True)
    ax.grid(which="minor", color=SURFACE, linewidth=2)
    ax.tick_params(which="minor", length=0)
    cb = fig.colorbar(im, ax=ax, fraction=0.04, pad=0.02)
    cb.set_label("success rate (%)", color=TEXT_2)
    cb.outline.set_visible(False)
    ax.set_title("Success rate per scene")
    subtitle(ax, "all cases of each scene")
    save(plt, fig, out_dir, "success_by_scene", cfg, saved)

    # 8. Failure reasons.
    def reason(msg):
        msg = re.sub(r"-?\d+(\.\d+)?", "#", msg or "unknown").strip()
        return msg if len(msg) <= 60 else msg[:57] + "..."
    failed = [r for r in runs if not r["success"]]
    if failed:
        counts = {}
        for r in failed:
            counts[reason(r["message"])] = counts.get(reason(r["message"]), 0) + 1
        top = [k for k, _ in sorted(counts.items(), key=lambda kv: -kv[1])][:5]
        cats = top + (["other"] if len(counts) > len(top) else [])
        fig, ax = plt.subplots(figsize=(9, 0.5 * len(algs) + 2.4))
        left = np.zeros(len(algs))
        for i, c in enumerate(cats):
            vals = np.array([sum(1 for r in failed if r["algorithm"] == a and
                                 ((reason(r["message"]) == c) if c != "other" else reason(r["message"]) not in top))
                             for a in algs], float)
            ax.barh(range(len(algs)), vals, left=left, height=0.6, color=SERIES[i] if c != "other" else "#b3b3b3",
                    edgecolor=SURFACE, linewidth=2, label=c)
            left += vals
        for j, total in enumerate(left):
            ax.text(total, j, f"  {total:.0f}", va="center", fontsize=8, color=TEXT)
        ax.set_yticks(range(len(algs)), algs)
        ax.invert_yaxis()
        ax.set_xlabel("failed runs")
        ax.grid(axis="y", visible=False)
        ax.legend(loc="upper left", bbox_to_anchor=(0, -0.18), ncol=1)
        ax.set_title("Why runs failed")
        subtitle(ax, f"{len(failed)} of {len(runs)} runs; numbers in messages replaced by #")
        save(plt, fig, out_dir, "failure_reasons", cfg, saved)
    else:
        print("note: no failed runs, skipping failure_reasons")

    print("saved:\n  " + "\n  ".join(str(f) for f in saved))
    if cfg.show:
        plt.show()


if __name__ == "__main__":
    main()
