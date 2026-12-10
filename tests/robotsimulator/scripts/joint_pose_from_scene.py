#!/usr/bin/env python3
"""EC66 joint goal above the box in a scene file.

    python3 ik.py scene_x.xml

The scene file includes the main scene and adds one box. The script finds the
box, takes the centre of its top face, adds 10 cm straight up, and solves IK so
the flange (site `tcp`) sits there facing straight down. The rotation about the
vertical axis is left free, so it picks the solution with the least joint
travel from the `home` keyframe that is not in collision, and prints the
planner command that moves there.

The file name is looked up as given, then in library/models/ under the current
directory, this script's directory and their parents.

  pip install mujoco numpy
"""
import os
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

JOINTS = [f"joint{i}" for i in range(1, 7)]
SITE = "tcp"             # the flange
APPROACH_AXIS = 2        # the site's local axis that should point down (z)
HEIGHT_ABOVE_BOX = 0.10  # m, above the top face
SEEDS = 200


def find_scene(name):
    """Resolve the scene file name to a path inside library/models/."""
    given = Path(name)
    if given.is_file():
        return given.resolve()
    here = Path(__file__).resolve().parent
    tried = []
    for start in (Path.cwd(), here):
        for d in (start, *start.parents):
            cand = d / "library" / "models" / given.name
            if cand.is_file():
                return cand.resolve()
            tried.append(str(cand))
    sys.exit(f"{name} not found (also tried library/models/ from {Path.cwd()} and {here})")


def main_scene(path):
    """The file the scene includes (read loosely: MuJoCo accepts XML that Python's parser rejects)."""
    text = path.read_text(errors="replace")
    for inc in re.findall(r"<include\s+file\s*=\s*[\"']([^\"']+)[\"']", text):
        cand = (path.parent / inc).resolve()
        if cand.is_file() and cand != path:
            return cand
    cand = path.parent / "scene.xml"
    if cand.is_file() and cand.resolve() != path:
        return cand
    sys.exit(f"can't find the main scene that {path.name} includes")


def boxes(m):
    """(geom id, world position, half-sizes) of every box, arm at its default pose."""
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return [(g, d.geom_xpos[g].copy(), m.geom_size[g].copy())
            for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]


def added_box(path, m):
    """Geom id of the one box this scene adds on top of the main scene."""
    base = boxes(mujoco.MjModel.from_xml_path(str(main_scene(path))))
    new = [g for g, p, s in boxes(m)
           if not any(np.allclose(p, bp, atol=1e-6) and np.allclose(s, bs, atol=1e-9)
                      for _, bp, bs in base)]
    if len(new) != 1:
        types = {mujoco.mjtGeom(t).name.replace("mjGEOM_", "").lower() for t in m.geom_type}
        sys.exit(f"{path.name} should add exactly one box geom (type=\"box\") to the main scene; "
                 f"found {len(new)}. Geom types in the scene: {', '.join(sorted(types))}")
    return new[0]


def box_top(m, d, gid):
    """Centre of the box face that points most upward, in world coordinates."""
    R = d.geom_xmat[gid].reshape(3, 3)
    k = int(np.argmax(np.abs(R[2])))            # local axis closest to world z
    sign = np.sign(R[2, k])
    return d.geom_xpos[gid] + sign * m.geom_size[gid][k] * R[:, k]


class Arm:
    def __init__(self, path):
        self.m = mujoco.MjModel.from_xml_path(str(path))
        self.d = mujoco.MjData(self.m)
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, SITE)
        if self.site < 0:
            sys.exit(f"site '{SITE}' not found in {path.name}")
        ids = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in JOINTS]
        if min(ids) < 0:
            sys.exit(f"joints {JOINTS} not all found in {path.name}")
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in ids])
        self.dadr = np.array([self.m.jnt_dofadr[j] for j in ids])
        self.lo = np.full(6, -2 * np.pi)
        self.hi = np.full(6, 2 * np.pi)
        for k, j in enumerate(ids):
            if self.m.jnt_limited[j]:
                self.lo[k], self.hi[k] = self.m.jnt_range[j]
        key = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_KEY, "home")
        self.base_qpos = (self.m.key_qpos[key] if key >= 0 else self.m.qpos0).copy()
        self.home = self.base_qpos[self.qadr].copy()

    def set(self, q):
        self.d.qpos[:] = self.base_qpos
        self.d.qpos[self.qadr] = q
        mujoco.mj_forward(self.m, self.d)

    def error(self, q, pos, axis):
        """Position error and the rotation that turns the approach axis onto `axis`."""
        self.set(q)
        cur = self.d.site_xmat[self.site].reshape(3, 3)[:, APPROACH_AXIS]
        return pos - self.d.site_xpos[self.site], np.cross(cur, axis), float(cur @ axis)

    def solve(self, q, pos, axis, iters=300, damping=1e-3):
        jp = np.zeros((3, self.m.nv))
        jr = np.zeros((3, self.m.nv))
        for _ in range(iters):
            ep, er, cos = self.error(q, pos, axis)
            if np.linalg.norm(ep) < 1e-5 and cos > np.cos(1e-4):
                return q, True
            mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
            J = np.vstack([jp, jr])[:, self.dadr]
            e = np.concatenate([ep, er if cos > 0 else er + 0.5 * np.cross(axis, [1, 0, 0])])
            dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
            step = np.linalg.norm(dq)
            if step > 0.5:
                dq *= 0.5 / step
            q = np.clip(q + dq, self.lo, self.hi)
        ep, _, cos = self.error(q, pos, axis)
        return q, np.linalg.norm(ep) < 1e-4 and cos > np.cos(np.radians(0.05))

    def contacts(self, q):
        """Geom pairs that penetrate (arm in the box, an obstacle, the floor or itself)."""
        self.set(q)
        pairs = set()
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if c.dist < 0:
                pairs.add("/".join(
                    mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, g)
                    or mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY, self.m.geom_bodyid[g])
                    or f"geom{g}" for g in (c.geom1, c.geom2)))
        return sorted(pairs)


def wrap_to_limits(q, lo, hi):
    """Move each angle by full turns toward 0 while staying within its limits."""
    q = q.copy()
    for k in range(6):
        for cand in (q[k] - 2 * np.pi, q[k] + 2 * np.pi):
            if lo[k] <= cand <= hi[k] and abs(cand) < abs(q[k]):
                q[k] = cand
    return q


def main():
    if len(sys.argv) != 2 or sys.argv[1] in ("-h", "--help"):
        sys.exit(__doc__)
    path = find_scene(sys.argv[1])

    arm = Arm(path)
    gid = added_box(path, arm.m)
    arm.set(arm.home)
    name = (mujoco.mj_id2name(arm.m, mujoco.mjtObj.mjOBJ_GEOM, gid)
            or mujoco.mj_id2name(arm.m, mujoco.mjtObj.mjOBJ_BODY, arm.m.geom_bodyid[gid]))
    top = box_top(arm.m, arm.d, gid)
    goal = top + np.array([0, 0, HEIGHT_ABOVE_BOX])
    down = np.array([0.0, 0.0, -1.0])
    label = name or f"geom{gid}"
    print(f"scene  {path}")
    print(f"box    {label}: top face centre at {np.round(top * 1000, 1)} mm")
    print(f"goal   flange at {np.round(goal * 1000, 1)} mm, facing down")

    rng = np.random.default_rng(0)
    lo, hi = np.maximum(arm.lo, -np.pi), np.minimum(arm.hi, np.pi)
    found = []
    for s in [arm.home] + [rng.uniform(lo, hi) for _ in range(SEEDS)]:
        q, ok = arm.solve(s.copy(), goal, down)
        if ok:
            found.append(wrap_to_limits(q, arm.lo, arm.hi))
    if not found:
        sys.exit("no IK solution: the goal is out of reach or outside the joint limits")

    found.sort(key=lambda q: np.sum(np.abs(q - arm.home)))
    sols = []
    for q in found:
        if not any(np.max(np.abs((q - p + np.pi) % (2 * np.pi) - np.pi)) < np.radians(0.5)
                   for p, _ in sols):
            sols.append((q, arm.contacts(q)))
    free = [q for q, hit in sols if not hit]

    print(f"\n{len(sols)} solution(s), {len(free)} not in collision, "
          f"ranked by joint travel from home (deg):")
    for q, hit in sols[:8]:
        deg = " ".join(f"{v:8.2f}" for v in np.degrees(q))
        travel = np.degrees(np.sum(np.abs(q - arm.home)))
        print(f"  {deg}   travel {travel:6.1f}" + (f"   COLLISION {', '.join(hit)}" if hit else ""))
    if len(sols) > 8:
        print(f"  ... {len(sols) - 8} more")
    if not free:
        sys.exit("every solution is in collision")

    # The command, with paths that work from the current directory.
    root = path.parent.parent.parent if path.parent.parent.name == "library" else Path.cwd()
    planner = os.path.relpath(root / "build" / "planner" / "planner")
    planner = planner if planner.startswith((".", "/")) else "./" + planner
    best = " ".join(f"{v:.2f}" for v in np.degrees(free[0]))
    print(f"\n{planner} --model {os.path.relpath(path)} --goal {best}            # dry run")
    print(f"{planner} --model {os.path.relpath(path)} --goal {best} --execute")


if __name__ == "__main__":
    main()