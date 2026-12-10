#!/usr/bin/env python3
"""Generate random obstacle scenes for testing the EC66 planners, with start poses and goals.

    python3 tests/test_planning/generate_scenes.py [--config configs.yaml]

All settings are in the "scenes:" section of configs.yaml.

Writes library/models/test_scene_<ID>_obj<N>_seed<S>.xml (each includes scene.xml
and adds N fixed obstacles) and, in the output folder:
  scenes.csv   one row per scene: file, obstacles, check results
  starts.csv   start configurations per scene (collision-free arm poses; start 0 = home)
  goals.csv    goal poses per scene (flange position + orientation) with one
               collision-free joint solution each
  cases.csv    every start x goal pair of a scene, with both joint sets and whether
               the straight joint move between them collides (what the benchmark runs)
  generation_config.yaml  the settings used

A scene is kept only if
  * every obstacle's centroid is within the arm's reach (the flange can be placed
    there in the empty scene, so the obstacle sits where the arm works),
  * the obstacles keep the margin from the arm at the home pose, stay clear of the
    base and don't overlap each other,
  * the obstacles don't wall off the workspace: of a fixed set of probe points the
    arm reaches in the empty scene, at least min_free_fraction of those not right
    next to an obstacle are still reachable without collision,
  * enough goals and starts are found.

Collision checks work like the planner's: every moving link must keep the margin
from everything else, including the arm's own non-adjacent links; link pairs that
are within the margin in every pose of the empty arm are only checked for
penetration. Meshes count as their convex hulls (MuJoCo's collision geometry).

Needs: pip install mujoco numpy pyyaml
"""
import csv
import datetime
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

from planning_config import load_section, path, save_section

JOINTS = [f"joint{i}" for i in range(1, 7)]
SITE = "tcp"
TOOL_AXIS = 2            # site axis that points out of the flange
COLORS = ["0.85 0.45 0.2 1", "0.2 0.55 0.85 1", "0.3 0.7 0.35 1",
          "0.75 0.3 0.6 1", "0.85 0.75 0.2 1", "0.5 0.5 0.55 1"]
PROBE_KEEPOUT = 0.10     # m: probes this close to an obstacle's bounding sphere don't count

DEFAULTS = {
    "num_scenes": 20, "max_objects": 4, "goals_per_scene": 10, "starts_per_scene": 3,
    "include_home_start": True, "margin_mm": 10.0, "goal_cone_deg": 30.0,
    "min_free_fraction": 0.9, "probes": 40, "seed": 0, "start_id": 0, "clean": True,
    "models_dir": None, "output_dir": "planning_data",
    "obstacles": {
        "shape_weights": {"box": 3, "cylinder": 2, "sphere": 1},
        "box_half_size_m": [0.03, 0.12], "cylinder_radius_m": [0.03, 0.10],
        "cylinder_half_height_m": [0.05, 0.25], "sphere_radius_m": [0.04, 0.12],
        "floating_fraction": 0.5, "base_clearance_m": 0.22, "min_gap_m": 0.05,
    },
}


# ---------------------------------------------------------------- locations
def find_models_dir(given):
    if given:
        if not (given / "scene.xml").is_file():
            sys.exit(f"{given}/scene.xml not found (scenes.models_dir)")
        return given
    here = Path(__file__).resolve().parent
    for d in (here, *here.parents, Path.cwd(), *Path.cwd().parents):
        for sub in ("library/models", "libraries/models"):
            if (d / sub / "scene.xml").is_file():
                return (d / sub).resolve()
    sys.exit("could not find library/models/scene.xml above this script; set scenes.models_dir")


# ---------------------------------------------------------------- the arm
class Arm:
    """IK and margin-based collision checks for the EC66 in a compiled model."""

    def __init__(self, m, margin, relaxed_keys=None):
        self.m, self.d, self.margin = m, mujoco.MjData(m), margin
        ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        if min(ids) < 0:
            sys.exit(f"joints {JOINTS} not all found in the model")
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, SITE)
        if self.site < 0:
            sys.exit(f"site '{SITE}' not found in the model")
        self.qadr = np.array([m.jnt_qposadr[j] for j in ids])
        self.dadr = np.array([m.jnt_dofadr[j] for j in ids])
        self.lo = np.array([m.jnt_range[j][0] if m.jnt_limited[j] else -2 * np.pi for j in ids])
        self.hi = np.array([m.jnt_range[j][1] if m.jnt_limited[j] else 2 * np.pi for j in ids])
        key = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
        self.base_qpos = (m.key_qpos[key] if key >= 0 else m.qpos0).copy()
        self.home = self.base_qpos[self.qadr].copy()

        # Moving geoms: those on joint1's body and below it.
        first = m.jnt_bodyid[ids[0]]

        def moves(b):
            while b > 0:
                if b == first:
                    return True
                b = m.body_parentid[b]
            return False
        collides = [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
        self.moving = [g for g in collides if moves(m.geom_bodyid[g])]
        static = [g for g in collides if not moves(m.geom_bodyid[g])]
        self.obstacles = [g for g in static if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
                                                or "").startswith("obstacle_")]
        others = [g for g in static if g not in self.obstacles]

        def adjacent(a, b):
            ba, bb = m.geom_bodyid[a], m.geom_bodyid[b]
            return ba == bb or m.body_parentid[ba] == bb or m.body_parentid[bb] == ba
        self.obstacle_pairs = [(a, b) for a in self.moving for b in self.obstacles]
        self.arm_pairs = [(a, b) for i, a in enumerate(self.moving) for b in self.moving[i + 1:]
                          if not adjacent(a, b)]
        self.arm_pairs += [(a, b) for a in self.moving for b in others if not adjacent(a, b)]
        self.relaxed = set()
        if relaxed_keys is not None:
            self.relaxed = {p for p in self.arm_pairs if self.pair_key(p) in relaxed_keys}

    # Geom ids shift when obstacles are added to the worldbody; (body, index in
    # body) doesn't, so pairs found in the empty arm are stored that way.
    def geom_key(self, g):
        b = self.m.geom_bodyid[g]
        return int(b), int(g - self.m.body_geomadr[b])

    def pair_key(self, p):
        return self.geom_key(p[0]), self.geom_key(p[1])

    def random_q(self, rng):
        return rng.uniform(np.maximum(self.lo, -np.pi), np.minimum(self.hi, np.pi))

    def set(self, q):
        self.d.qpos[:] = self.base_qpos
        self.d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_comPos(self.m, self.d)

    def dist(self, a, b, distmax):
        return mujoco.mj_geomDistance(self.m, self.d, a, b, distmax, None)

    def valid(self, q, check_arm=True):
        """True if q keeps the margin (penetration only for relaxed pairs)."""
        self.set(q)
        for a, b in self.obstacle_pairs:
            if self.dist(a, b, self.margin) < self.margin:
                return False
        if check_arm:
            for p in self.arm_pairs:
                need = 0.0 if p in self.relaxed else self.margin
                if self.dist(p[0], p[1], self.margin) < need:
                    return False
        return True

    def obstacle_clearance(self, q, distmax=0.5):
        self.set(q)
        return min((self.dist(a, b, distmax) for a, b in self.obstacle_pairs), default=distmax)

    def straight_move_valid(self, q0, q1, step_deg=1.0):
        """True if the straight joint-space move q0 -> q1 keeps the margin."""
        n = max(1, int(np.ceil(np.degrees(np.abs(q1 - q0).max()) / step_deg)))
        return all(self.valid(q0 + (q1 - q0) * t) for t in np.linspace(0, 1, n + 1))

    def fk(self, q):
        self.set(q)
        return self.d.site_xpos[self.site].copy(), self.d.site_xmat[self.site].reshape(3, 3).copy()

    def solve(self, q, pos, quat=None, iters=150, damping=1e-3):
        """Damped least squares from q. Returns (q, converged)."""
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        for _ in range(iters):
            self.set(q)
            e = [pos - self.d.site_xpos[self.site]]
            if quat is not None:
                cur = np.zeros(4)
                mujoco.mju_mat2Quat(cur, self.d.site_xmat[self.site])
                local = np.zeros(3)
                mujoco.mju_subQuat(local, quat, cur)
                e.append(self.d.site_xmat[self.site].reshape(3, 3) @ local)
            e = np.concatenate(e)
            if np.linalg.norm(e[:3]) < 1e-5 and (quat is None or np.linalg.norm(e[3:]) < 1e-4):
                return q, True
            mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
            J = (np.vstack([jp, jr]) if quat is not None else jp)[:, self.dadr]
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(len(e)), e)
            n = np.linalg.norm(dq)
            if n > 0.5:
                dq *= 0.5 / n
            q = np.clip(q + dq, self.lo, self.hi)
        return q, False

    def reach(self, pos, rng, quat=None, seeds=24, first=None, want=1):
        """Collision-free IK solutions (up to `want`), closest to home first."""
        starts = ([first] if first is not None else []) + [self.home] + \
                 [self.random_q(rng) for _ in range(seeds)]
        found = []
        for s in starts:
            q, ok = self.solve(np.array(s, dtype=float), pos, quat)
            if ok and self.valid(q):
                found.append(q)
                if len(found) >= want:
                    break
        found.sort(key=lambda q: np.abs(q - self.home).sum())
        return found


def find_relaxed_pairs(arm, rng, samples=300):
    """Arm pairs within the margin in every random pose of the empty arm."""
    close = None
    for _ in range(samples):
        arm.set(arm.random_q(rng))
        now = {p for p in arm.arm_pairs if arm.dist(p[0], p[1], arm.margin) < arm.margin}
        close = now if close is None else close & now
    return {arm.pair_key(p) for p in (close or set())}


def workspace(arm, rng, samples=4000):
    """Base position and the flange's reachable radius and height range."""
    arm.set(arm.home)
    j1 = mujoco.mj_name2id(arm.m, mujoco.mjtObj.mjOBJ_JOINT, JOINTS[0])
    base = arm.d.xanchor[j1].copy()          # a point on joint 1's axis
    pts = np.array([arm.fk(arm.random_q(rng))[0] for _ in range(samples)]) - base
    r = np.hypot(pts[:, 0], pts[:, 1])
    return base, float(np.percentile(r, 99.5)), float(pts[:, 2].min()), float(pts[:, 2].max())


# ---------------------------------------------------------------- poses
def rot(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * K @ K


def random_orientation(rng, cone_deg):
    """Tool axis within cone_deg of straight down, random rotation about it."""
    R = rot([1, 0, 0], math.pi)                         # tool z pointing down
    if TOOL_AXIS != 2:
        R = R @ rot(np.eye(3)[(TOOL_AXIS + 1) % 3], math.pi / 2)
    R = rot([0, 0, 1], rng.uniform(-math.pi, math.pi)) @ R
    cos_t = rng.uniform(math.cos(math.radians(cone_deg)), 1.0)
    az = rng.uniform(-math.pi, math.pi)
    R = rot([math.cos(az), math.sin(az), 0], math.acos(cos_t)) @ R
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.flatten())
    return q, R


def rpy_deg(R):
    """Fixed-axis roll/pitch/yaw (R = Rz Ry Rx), degrees."""
    return np.degrees([math.atan2(R[2, 1], R[2, 2]),
                       math.asin(max(-1.0, min(1.0, -R[2, 0]))),
                       math.atan2(R[1, 0], R[0, 0])])


# ---------------------------------------------------------------- obstacles
def random_obstacle(rng, ob, base, r_max, z_top):
    shapes = [s for s in ("box", "cylinder", "sphere") if ob.shape_weights.get(s, 0) > 0]
    if not shapes:
        sys.exit("scenes.obstacles.shape_weights gives no shape a positive weight")
    w = np.array([ob.shape_weights[s] for s in shapes], float)
    kind = rng.choice(shapes, p=w / w.sum())
    if kind == "box":
        size = rng.uniform(*ob.box_half_size_m, 3)
        bound, half_h, footprint = float(np.linalg.norm(size)), size[2], float(np.hypot(size[0], size[1]))
    elif kind == "cylinder":
        size = np.array([rng.uniform(*ob.cylinder_radius_m), rng.uniform(*ob.cylinder_half_height_m)])
        bound, half_h, footprint = float(np.hypot(*size)), size[1], size[0]
    else:
        size = np.array([rng.uniform(*ob.sphere_radius_m)])
        bound, half_h, footprint = float(size[0]), size[0], size[0]
    lo = ob.base_clearance_m + footprint
    r = rng.uniform(lo, max(lo + 0.01, 0.95 * r_max))
    a = rng.uniform(-math.pi, math.pi)
    if rng.random() >= ob.floating_fraction:                 # standing on the floor
        z = half_h
    else:                                                    # floating
        z = rng.uniform(half_h + 0.05, max(half_h + 0.06, z_top))
    pos = np.array([base[0] + r * math.cos(a), base[1] + r * math.sin(a), z])
    yaw = rng.uniform(-math.pi, math.pi)
    quat = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    return {"type": str(kind), "pos": pos, "size": size, "quat": quat, "bound": bound}


def scene_xml(scene_id, obstacles, cfg, seed, data_dir):
    f = lambda v: " ".join(f"{x:.4f}" for x in v)
    geoms = "\n".join(
        f'    <geom name="obstacle_{i}" type="{o["type"]}" pos="{f(o["pos"])}" size="{f(o["size"])}" '
        f'quat="{f(o["quat"])}" rgba="{COLORS[i % len(COLORS)]}"/>' for i, o in enumerate(obstacles))
    return (f"<!-- Generated by tests/test_planning/generate_scenes.py on {datetime.date.today()}.\n"
            f"     scene {scene_id}: {len(obstacles)} fixed obstacle(s), seed {seed}, margin {cfg.margin_mm:g} mm.\n"
            f"     Its start poses and goals are in {data_dir.name}/starts.csv and goals.csv. -->\n"
            f'<mujoco model="ec66 test scene {scene_id:03d}">\n'
            f'  <include file="scene.xml"/>\n\n'
            f"  <worldbody>\n{geoms}\n  </worldbody>\n</mujoco>\n")


def check_config(c):
    for key in ("num_scenes", "max_objects", "goals_per_scene", "starts_per_scene", "probes"):
        if not isinstance(c[key], int) or c[key] < 1:
            sys.exit(f"scenes.{key} must be a whole number >= 1 (is {c[key]!r})")
    if not 0 <= c.min_free_fraction <= 1:
        sys.exit("scenes.min_free_fraction must be between 0 and 1")
    if not 0 <= c.obstacles.floating_fraction <= 1:
        sys.exit("scenes.obstacles.floating_fraction must be between 0 and 1")
    for key in ("box_half_size_m", "cylinder_radius_m", "cylinder_half_height_m", "sphere_radius_m"):
        v = c.obstacles[key]
        if not (isinstance(v, (list, tuple)) and len(v) == 2 and 0 < v[0] <= v[1]):
            sys.exit(f"scenes.obstacles.{key} must be [min, max] with 0 < min <= max (is {v!r})")


def write_csv(file, header, rows):
    with open(file, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for r in rows:
            w.writerow([round(float(v), 6) if isinstance(v, (float, np.floating)) else v for v in r])


# ---------------------------------------------------------------- main
def main():
    cfg, base_dir = load_section("scenes", DEFAULTS, __doc__)
    check_config(cfg)
    models = find_models_dir(path(cfg.models_dir, base_dir))
    data_dir = path(cfg.output_dir, base_dir)
    data_dir.mkdir(parents=True, exist_ok=True)
    margin = cfg.margin_mm / 1000.0
    print(f"config  {cfg._config_file}\nmodels  {models}\ndata    {data_dir}")
    if cfg.clean:
        old = sorted(models.glob("test_scene_*.xml"))
        for p in old:
            p.unlink()
        print(f"removed {len(old)} old test scene(s)")

    # The empty arm: relaxed pairs, workspace, probe points.
    rng = np.random.default_rng(cfg.seed)
    empty_model = mujoco.MjModel.from_xml_path(str(models / "scene.xml"))
    empty = Arm(empty_model, margin)
    relaxed = find_relaxed_pairs(empty, rng)
    empty = Arm(empty_model, margin, relaxed)
    base, r_max, z_min, z_max = workspace(empty, rng)
    print(f"arm     base at {np.round(base * 1000)} mm, reach ~{r_max * 1000:.0f} mm, "
          f"flange z {z_min * 1000:.0f}..{z_max * 1000:.0f} mm from the base, "
          f"{len(relaxed)} always-close pair(s) relaxed")
    home_ok = empty.valid(empty.home)
    if not home_ok:
        print("warning: the home pose itself breaks the margin in the empty scene "
              "(arm vs floor/base or itself); it is still used as a start if include_home_start")

    def sample_point(r_lo=0.15):
        while True:
            r = math.sqrt(rng.uniform(r_lo ** 2, r_max ** 2))
            a = rng.uniform(-math.pi, math.pi)
            z = base[2] + rng.uniform(max(z_min, -base[2] + 0.03), z_max)
            yield np.array([base[0] + r * math.cos(a), base[1] + r * math.sin(a), z])

    probes, gen = [], sample_point()
    while len(probes) < cfg.probes:
        p = next(gen)
        sol = empty.reach(p, rng, seeds=8)
        if sol:
            probes.append((p, sol[0]))
    print(f"probes  {len(probes)} reachable points in the empty scene")

    scene_rows, start_rows, goal_rows, case_rows = [], [], [], []
    candidate = models / ".candidate_test_scene.xml"
    sid, tries = cfg.start_id, 0
    try:
        while sid < cfg.start_id + cfg.num_scenes:
            tries += 1
            if tries > 30 * cfg.num_scenes:
                print("giving up: too many rejected scenes; try fewer objects or a lower min_free_fraction")
                break
            seed = cfg.seed + 1000 * sid + tries
            srng = np.random.default_rng(seed)
            n_obj = int(srng.integers(1, cfg.max_objects + 1))

            # Place obstacles one at a time.
            obstacles = []
            for _ in range(200):
                if len(obstacles) == n_obj:
                    break
                o = random_obstacle(srng, cfg.obstacles, base, r_max, base[2] + 0.9 * z_max)
                if any(np.linalg.norm(o["pos"] - p["pos"]) < o["bound"] + p["bound"] + cfg.obstacles.min_gap_m
                       for p in obstacles):
                    continue
                if not empty.reach(o["pos"], srng, seeds=12):     # centroid out of reach
                    continue
                obstacles.append(o)
            if len(obstacles) < n_obj:
                continue

            # Compile the scene exactly as it will be written, and check it.
            candidate.write_text(scene_xml(sid, obstacles, cfg, seed, data_dir))
            m = mujoco.MjModel.from_xml_path(str(candidate))
            arm = Arm(m, margin, relaxed)
            if not arm.valid(arm.home, check_arm=False):
                print(f"  rejected: obstacle within {cfg.margin_mm:g} mm of the arm at home")
                continue
            eligible = [(p, q) for p, q in probes
                        if all(np.linalg.norm(p - o["pos"]) > o["bound"] + PROBE_KEEPOUT for o in obstacles)]
            free = sum(1 for p, q in eligible if arm.valid(q) or arm.reach(p, srng, seeds=8, first=q))
            frac = free / len(eligible) if eligible else 1.0
            if frac < cfg.min_free_fraction:
                print(f"  rejected: only {free}/{len(eligible)} probe points still reachable")
                continue

            # Start poses: home (optional) + random collision-free configurations.
            starts = [arm.home.copy()] if cfg.include_home_start else []
            for _ in range(5000):
                if len(starts) >= cfg.starts_per_scene:
                    break
                q = arm.random_q(srng)
                if arm.valid(q) and all(np.abs(q - s).max() > math.radians(20) for s in starts):
                    starts.append(q)
            if len(starts) < cfg.starts_per_scene:
                print(f"  rejected: only {len(starts)} of {cfg.starts_per_scene} start poses found")
                continue

            # Random goal poses, kept if a collision-free IK solution exists.
            goals, attempts, gen = [], 0, sample_point()
            while len(goals) < cfg.goals_per_scene and attempts < 200 * cfg.goals_per_scene:
                attempts += 1
                p = next(gen)
                quat, R = random_orientation(srng, cfg.goal_cone_deg)
                sols = arm.reach(p, srng, quat=quat, seeds=16, want=3)
                if sols:
                    goals.append((p, quat, R, sols[0], arm.obstacle_clearance(sols[0])))
            if len(goals) < cfg.goals_per_scene:
                print(f"  rejected: only {len(goals)} of {cfg.goals_per_scene} goal poses found")
                continue

            # Accepted: write the scene and its rows.
            name = f"test_scene_{sid:03d}_obj{len(obstacles)}_seed{seed}.xml"
            candidate.replace(models / name)
            blocked = 0
            for si, qs in enumerate(starts):
                for gi, g in enumerate(goals):
                    collides = not arm.straight_move_valid(qs, g[3])
                    blocked += collides
                    case_rows.append([sid, name, si, gi, *np.round(np.degrees(qs), 4),
                                      *np.round(np.degrees(g[3]), 4), "yes" if collides else "no"])
            for si, qs in enumerate(starts):
                p, R = arm.fk(qs)
                start_rows.append([sid, name, si, "yes" if (si == 0 and cfg.include_home_start) else "no",
                                   *np.round(np.degrees(qs), 4), *np.round(p * 1000, 1),
                                   round(arm.obstacle_clearance(qs) * 1000, 1)])
            for gi, (p, quat, R, q, clear) in enumerate(goals):
                goal_rows.append([sid, name, gi, *np.round(p * 1000, 1), *np.round(quat, 6),
                                  *np.round(rpy_deg(R), 2), *np.round(np.degrees(q), 4), round(clear * 1000, 1)])
            home_clear = arm.obstacle_clearance(arm.home)
            n_cases = len(starts) * len(goals)
            print(f"scene {sid:03d}  {name}: {len(obstacles)} obstacle(s), {free}/{len(eligible)} probes "
                  f"reachable, {len(starts)} starts x {len(goals)} goals, {blocked}/{n_cases} need planning")
            scene_rows.append([sid, name, len(obstacles), seed, round(home_clear * 1000, 1), round(frac, 3),
                               len(starts), len(goals), blocked,
                               "; ".join(f'{o["type"]} at ({", ".join(f"{v * 1000:.0f}" for v in o["pos"])}) mm'
                                         for o in obstacles)])
            sid += 1
            tries = 0
    finally:
        if candidate.exists():
            candidate.unlink()

    jcols = [f"j{i}_deg" for i in range(1, 7)]
    write_csv(data_dir / "scenes.csv",
              ["scene_id", "scene_file", "n_obstacles", "seed", "home_clearance_mm", "probe_reachable_fraction",
               "n_starts", "n_goals", "n_cases_straight_move_collides", "obstacles"], scene_rows)
    write_csv(data_dir / "starts.csv",
              ["scene_id", "scene_file", "start_id", "is_home", *jcols, "x_mm", "y_mm", "z_mm",
               "obstacle_clearance_mm"], start_rows)
    write_csv(data_dir / "goals.csv",
              ["scene_id", "scene_file", "goal_id", "x_mm", "y_mm", "z_mm", "qw", "qx", "qy", "qz",
               "roll_deg", "pitch_deg", "yaw_deg", *jcols, "obstacle_clearance_mm"], goal_rows)
    write_csv(data_dir / "cases.csv",
              ["scene_id", "scene_file", "start_id", "goal_id", *[f"start_{c}" for c in jcols],
               *[f"goal_{c}" for c in jcols], "straight_move_collides"], case_rows)
    cfg_used = dict(cfg)
    cfg_used["models_dir"] = str(models)
    cfg_used["generated"] = str(datetime.datetime.now().replace(microsecond=0))
    cfg_used["notes"] = {
        "frame": "MuJoCo world frame; poses are of site 'tcp' (the flange)",
        "rpy": "fixed axes X, Y, Z: R = Rz(yaw) Ry(pitch) Rx(roll)",
        "goal joints": "one collision-free IK solution per goal, closest to home",
        "clearance": "obstacle clearance is capped at 500 mm",
        "straight_move_collides": "yes = the plain joint move start->goal breaks the margin",
    }
    save_section(type(cfg)(cfg_used), data_dir / "generation_config.yaml")

    print(f"\n{len(scene_rows)} scene(s), {len(start_rows)} starts, {len(goal_rows)} goals, "
          f"{len(case_rows)} start/goal cases -> {data_dir}")
    if case_rows:
        r = case_rows[0]
        print("example:\n  ./build/applications/planner/planner --model library/models/" + r[1] +
              " --start " + " ".join(f"{v:g}" for v in r[4:10]) + " --goal " +
              " ".join(f"{v:g}" for v in r[10:16]))


if __name__ == "__main__":
    main()
