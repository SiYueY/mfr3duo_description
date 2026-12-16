#!/usr/bin/env python3
"""Real-contact regression for the nominal low-speed model, not a hardware test."""

import argparse
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco as m
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


from support.grasp_scene import measure, prepare
from support.mjcf_fixture import Robot


def simulate(root, tmp, variant, shape, mass, radius, friction):
    rr, oids, p0 = prepare(root, tmp, variant, shape, mass, radius, friction, Robot)
    aa, dd = rr.model, rr.data
    openq, closeq = 0.0, 0.64
    rows = []

    def segment(label, duration, goal=None, v=0.0):
        init = rr.target.copy()
        both = {s: 0 for s in p0}
        forces = {s: 0.0 for s in p0}
        for k in range(round(duration * 1000)):
            if goal is not None:
                rr.target[:] = init + (goal - init) * min(
                    1, (k + 1) / max(1, duration * 1000 - 500)
                )
            rr.step((v, 0, 0))
            hits = {s: set() for s in p0}
            for j in range(dd.ncon):
                c = dd.contact[j]
                b1, b2 = aa.geom_bodyid[c.geom1], aa.geom_bodyid[c.geom2]
                for side, b in oids.items():
                    if b not in (b1, b2):
                        continue
                    other = b2 if b1 == b else b1
                    n = m.mj_id2name(aa, m.mjtObj.mjOBJ_BODY, int(other))
                    if n.startswith(side) and "finger_tip_link" in n:
                        hits[side].add(n)
                        f = np.zeros(6)
                        m.mj_contactForce(aa, dd, j, f)
                        forces[side] = max(forces[side], float(f[0]))
            for s in p0:
                both[s] += len(hits[s]) == 2

        m.mj_forward(aa, dd)
        row = {
            "phase": label,
            "steps": round(duration * 1000),
            "both": both,
            "peak_contact_N": forces,
            "warnings": sum(int(x.number) for x in dd.warning),
            "objects": {},
        }
        for s, b in oids.items():
            f = dd.site(s + "_flange")
            row["objects"][s] = {
                "pos": dd.xpos[b].tolist(),
                "quat": dd.xquat[b].tolist(),
                "rel": (f.xmat.reshape(3, 3).T @ (dd.xpos[b] - f.xpos)).tolist(),
            }
        rows.append(row)

    segment("settle", 0.4)
    g = rr.target.copy()
    g[rr.grip] = closeq
    segment("close", 2, g)
    g = rr.target.copy()
    g[rr.spine] = 0.22
    segment("lift", 2, g)
    segment("hold", 1)
    segment("carry", 2.4, v=0.1)
    segment("stop", 0.7)
    g = rr.target.copy()
    g[rr.spine] = 0.1
    segment("lower", 2, g)
    g = rr.target.copy()
    g[rr.grip] = openq
    segment("open", 1.6, g)
    segment("released", 1)
    return measure(rows, p0)


class GraspRegression(unittest.TestCase):
    def test_cylinder_grasp_both_arms(self):
        for variant, radius in (("vision_kit", 0.018),):
            with (
                self.subTest(variant=variant),
                tempfile.TemporaryDirectory() as directory,
            ):
                metrics, rows = simulate(
                    ROOT, Path(directory), variant, "cylinder", 0.16, radius, 0.8
                )
                self.assertTrue(all(row["warnings"] == 0 for row in rows))
                for side, x in metrics.items():
                    self.assertGreaterEqual(x["lift_m"], 0.08, (side, x))
                    self.assertGreaterEqual(x["carry_m"], 0.20, (side, x))
                    self.assertLessEqual(x["slip_m"], 0.010, (side, x))
                    self.assertLessEqual(x["place_xy_error_m"], 0.015, (side, x))
                    self.assertLessEqual(x["place_z_error_m"], 0.003, (side, x))
                    self.assertGreaterEqual(x["hold_contact_fraction"], 0.99, (side, x))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--package-root", type=Path, default=ROOT)
    args, rest = parser.parse_known_args()
    ROOT = args.package_root.resolve()
    unittest.main(argv=[sys.argv[0], *rest], verbosity=2)
