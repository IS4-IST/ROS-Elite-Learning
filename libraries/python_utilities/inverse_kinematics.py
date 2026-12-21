import copy

import mujoco
import numpy as np

def rad2deg(angles_in_radians):
    DEG = np.pi / 180
    return np.asarray(angles_in_radians) / DEG


def deg2rad(angles_in_degrees):
    DEG = np.pi / 180
    return np.asarray(angles_in_degrees) * DEG


class Robot:
    """The robot in a scene: its joints, the planner's collision rule, and IK.

    Everything that depends only on the scene is done here, once:
    - the arm's joints: the hinge and slide joints on the path from `site`'s body up
      to the world, base first (joints of other bodies are not on that path)
    - the collision rule of the C++ planner (planner.h): a configuration is valid when
      it is within the joint limits and every contact involving a moving arm link is at
      least `margin` (m) away
    """

    def __init__(self, model, margin=0.01, site="tcp"):
        self.m = copy.copy(model)       
        self.m.geom_margin[:] = margin 
        self.m.geom_gap[:] = 0
        self.d = mujoco.MjData(self.m)
        self.margin = margin

        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, site)
        if self.site < 0:
            raise ValueError(f"site '{site}' not found in the model")
        ids = []
        body = self.m.site_bodyid[self.site]
        while body > 0:                                    # body 0 is the world
            first = self.m.body_jntadr[body]
            for j in range(first, first + self.m.body_jntnum[body]):
                if self.m.jnt_type[j] in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                    ids.append(j)
            body = self.m.body_parentid[body]
        if not ids:
            raise ValueError(f"no joints move site '{site}'")
        ids.reverse()
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in ids])
        self.dadr = np.array([self.m.jnt_dofadr[j] for j in ids])
        self.lower = np.array([rad2deg(self.m.jnt_range[j][0]) if self.m.jnt_limited[j] else -360.0 for j in ids])
        self.upper = np.array([rad2deg(self.m.jnt_range[j][1]) if self.m.jnt_limited[j] else 360.0 for j in ids])
        key = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_KEY, "home")
        self.home = rad2deg(self.m.key_qpos[key][self.qadr]) if key >= 0 else np.zeros(len(ids))

       
        first = self.m.jnt_bodyid[ids[0]]
        root = self.m.body_rootid[first]
        self.moving = np.zeros(self.m.nbody, bool)
        arm = np.zeros(self.m.nbody, bool)
        for b in range(1, self.m.nbody):
            a = b
            while a > 0 and a != first:
                a = self.m.body_parentid[a]
            self.moving[b] = a == first
            arm[b] = self.m.body_rootid[b] == root
        mujoco.mj_forward(self.m, self.d) 

        # Ok this needs some explanation- imagine your margin is big, and two successive links are
        # close to eachother. The colision check will always fail. Thus we sample lots of random poses
        # to understand if the method will fail because of this phenomena. If yes, then we kinda close our 
        # eyes when these colisions occur :)
        rng = np.random.default_rng(12345)
        self.relaxed = None
        for _ in range(500):
            self.d.qpos[self.qadr] = deg2rad(rng.uniform(self.lower, self.upper))
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_collision(self.m, self.d)
            close = {(min(c.geom), max(c.geom)) for c in self.d.contact[:self.d.ncon]
                     if min(c.geom) >= 0 and c.dist < margin      # MuJoCo may report pairs just beyond it
                     and arm[self.m.geom_bodyid[c.geom[0]]] and arm[self.m.geom_bodyid[c.geom[1]]]}
            self.relaxed = close if self.relaxed is None else self.relaxed & close
            if not self.relaxed:
                break

    def valid(self, q_deg):
        """True if the arm at q (deg) is within its limits and keeps the margin."""
        q_deg = np.asarray(q_deg, float)
        if not np.all((q_deg >= self.lower) & (q_deg <= self.upper)):
            return False
        self.d.qpos[self.qadr] = deg2rad(q_deg)
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        for c in self.d.contact[:self.d.ncon]:
            g1, g2 = c.geom
            if g1 < 0 or g2 < 0:
                continue
            if not (self.moving[self.m.geom_bodyid[g1]] or self.moving[self.m.geom_bodyid[g2]]):
                continue
            need = 0.0 if (min(g1, g2), max(g1, g2)) in self.relaxed else self.margin
            if c.dist < need:
                return False
        return True

    def solve(self, pos, quat=None, ref=None, limits=None,
              attempts=100, iterations=50, bias=1e-4, seed=None):
        """Joint values (deg) that put the site at the target pose, or None.

        pos         target position 
        quat        target orientation (quaternion)
        ref         joints (deg) for the first attempt, normally the current ones. 
        limits      optional [(min, max)] per joint in deg, applied on top of the model's
                    limits; solutions outside them are rejected
        attempts    number of starts (ref, then random), so the result never depends on timing
        iterations  iterations per attempt before restarting (Haviland and Corke suggest 20-50)
        bias        Sugihara's damping bias, about 0.01 l^2 to l^2 for a typical link length l.
                    1e-4 (0.01 l^2 for the EC66's ~0.1 m wrist links) is one of the values
                    Haviland and Corke use; 1e-3 failed more often near singular poses
        seed        random seed for the restarts, for reproducible results
        """
        lower, upper = self.lower, self.upper
        if limits is not None:
            limits = np.asarray(limits, float)
            lower, upper = np.maximum(lower, limits[:, 0]), np.minimum(upper, limits[:, 1])
            if np.any(lower > upper):
                raise ValueError("the limits leave no range for some joint")
        pos = np.asarray(pos, float)
        if quat is not None:
            quat = np.asarray(quat, float) / np.linalg.norm(quat)

        rng = np.random.default_rng(seed)
        start = np.clip(np.asarray(self.home if ref is None else ref, float), lower, upper)
        for _ in range(attempts):
            q, converged = self._levenberg_marquardt(deg2rad(start), pos, quat, iterations, bias)
            q = rad2deg(q)
            if converged and np.all((q >= lower) & (q <= upper)) and self.valid(q):
                return q
            start = rng.uniform(lower, upper)   # next attempt from a random configuration
        return None

    def _levenberg_marquardt(self, q, pos, quat, iterations, bias):
        #Sugihara's Levenberg-Marquardt iteration from q (rad). Returns (q, converged).
        # DON'T CALL THIS - IN PYTHON A METHOD STARTING WITH _ MEANS THAT IT SHOULD NOT BE USED
        m, d, site = self.m, self.d, self.site
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        for _ in range(iterations):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            err = [pos - d.site_xpos[site]]
            if quat is not None:
                current = np.zeros(4)
                mujoco.mju_mat2Quat(current, d.site_xmat[site])
                local = np.zeros(3)
                mujoco.mju_subQuat(local, quat, current)
                err.append(d.site_xmat[site].reshape(3, 3) @ local) 
            err = np.concatenate(err)
            if np.linalg.norm(err[:3]) < 1e-6 and (quat is None or np.linalg.norm(err[3:]) < 1e-5):
                return q, True
            mujoco.mj_jacSite(m, d, jacp, jacr, site)
            J = (np.vstack([jacp, jacr]) if quat is not None else jacp)[:, self.dadr]
            E = 0.5 * err @ err
            A = J.T @ J + (E + bias) * np.eye(len(self.dadr))
            delta = np.linalg.solve(A, J.T @ err)
            q = q + delta
        return q, False

def test():
    """Basic checks for libraries/planning/inverse_kinematics.py.

    For each scene, random collision-free configurations are turned into target poses
    (forward kinematics), and Robot.solve must find a valid configuration reaching them
    again, starting from "home". Also: custom limits are respected, an unreachable
    target returns None.

        python3 libraries/planning/inverse_kinematics.py
    pip install mujoco numpy
    """
    import sys
    from pathlib import Path

    import mujoco
    import numpy as np

    ROOT = Path(__file__).resolve().parents[2]

    SCENES = ["scene.xml", "scene_cell.xml", "scene_pillar.xml"]
    TARGETS = 20
    failures = 0


    def check(ok, text):
        nonlocal failures
        print(("PASS " if ok else "FAIL ") + text)
        failures += not ok


    def site_pose(model, arm, q_deg):
        d = mujoco.MjData(model)
        d.qpos[arm.qadr] = np.radians(q_deg)
        mujoco.mj_kinematics(model, d)
        site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tcp")
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, d.site_xmat[site])
        return d.site_xpos[site].copy(), quat


    def pose_error(model, arm, q_deg, pos, quat):
        p, r = site_pose(model, arm, q_deg)
        angle = 2 * np.degrees(np.arccos(min(1.0, abs(np.dot(r, quat)))))
        return np.linalg.norm(p - pos) * 1000, angle   # mm, deg


    for scene in SCENES:
        model = mujoco.MjModel.from_xml_path(str(ROOT / "libraries" / "models" / scene))
        arm = Robot(model)
        rng = np.random.default_rng(0)

        solved, worst_mm, worst_deg = 0, 0.0, 0.0
        for _ in range(TARGETS):
            while True:
                q_true = rng.uniform(arm.lower, arm.upper)
                if arm.valid(q_true):
                    break
            pos, quat = site_pose(model, arm, q_true)
            q = arm.solve(pos, quat, seed=1)
            if q is not None and arm.valid(q):
                e_mm, e_deg = pose_error(model, arm, q, pos, quat)
                worst_mm, worst_deg = max(worst_mm, e_mm), max(worst_deg, e_deg)
                solved += e_mm < 0.1 and e_deg < 0.01
        check(solved == TARGETS, f"{scene}: {solved}/{TARGETS} targets reached with a valid configuration "
                                f"(worst error {worst_mm:.4f} mm, {worst_deg:.5f} deg)")

        # custom limits: every joint within +-90 deg of zero
        limits = [(-90, 90)] * 6
        q = arm.solve(pos, quat, limits=limits, seed=1)
        inside = q is None or all(lo <= v <= hi for v, (lo, hi) in zip(q, limits))
        check(inside, f"{scene}: custom limits respected ({'no solution within them' if q is None else 'solution found'})")

        # far outside the workspace
        q = arm.solve([3.0, 0.0, 0.5], seed=1)
        check(q is None, f"{scene}: unreachable target returns None")

    print("all checks passed" if failures == 0 else f"{failures} check(s) failed")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    test()