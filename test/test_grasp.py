#!/usr/bin/env python3
"""Real-contact regression for the nominal low-speed model, not a hardware test."""

import argparse
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco as m
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def simulate(root, tmp, variant, shape, mass, radius, friction):
    """Move to a reachable top-down grasp, lift, carry, lower and release.
    Only the initial state is copied from a physically aligned robot.
    The test scene adds two independently supported free rigid bodies.
    """
    M = root / "mjcf"
    (tmp / "mjcf").mkdir()
    for directory in ("components", "variants", "meshes", "scenes"):
        (tmp / "mjcf" / directory).symlink_to(M / directory, target_is_directory=True)
    (tmp / "meshes").symlink_to(root / "meshes", target_is_directory=True)
    sys.path.insert(0, str(root / "examples"))
    from mjcf_runtime import Robot

    a = m.MjModel.from_xml_path(str(M / f"scene_{variant}.xml"))
    r = Robot(a)
    r.target[r.spine] = 0.1
    hand = variant == "franka_hand"
    openq = 0.04 if hand else 0.0
    closeq = 0.0 if hand else 0.64
    r.target[r.grip] = openq
    for _ in range(1500):
        r.step()
    m.mj_forward(a, r.data)
    d = m.MjData(a)
    d.qpos[:] = r.data.qpos
    m.mj_forward(a, d)
    Q = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float)
    if hand:
        c = math.sqrt(0.5)
        Q = Q @ np.array([[c, -c, 0], [c, c, 0], [0, 0, 1.0]])
    target = r.target.copy()
    for side in ("left", "right"):
        ids = np.array(
            [a.joint(side + "_fr3v2_1_joint" + str(i)).id for i in range(1, 8)]
        )
        qids = a.jnt_qposadr[ids]
        vids = a.jnt_dofadr[ids]
        desired = np.array([0.96, 0.34 if side == "left" else -0.34, 1.27])
        qtar = np.zeros(4)
        m.mju_mat2Quat(qtar, Q.ravel())
        for it in range(400):
            m.mj_forward(a, d)
            s = d.site(side + "_flange")
            qcur = np.zeros(4)
            m.mju_mat2Quat(qcur, s.xmat)
            qcur[1:] *= -1
            dq = np.zeros(4)
            m.mju_mulQuat(dq, qtar, qcur)
            rot = np.zeros(3)
            m.mju_quat2Vel(rot, dq, 1.0)
            err = np.r_[desired - s.xpos, rot]
            if np.linalg.norm(err) < 1e-5:
                break
            jp = np.zeros((3, a.nv))
            jr = jp.copy()
            m.mj_jacSite(a, d, jp, jr, s.id)
            J = np.vstack([jp[:, vids], jr[:, vids]])
            delta = J.T @ np.linalg.solve(J @ J.T + 0.004 * np.eye(6), err)
            d.qpos[qids] = np.clip(
                d.qpos[qids] + np.clip(delta, -0.06, 0.06),
                a.jnt_range[ids, 0] + 0.01,
                a.jnt_range[ids, 1] - 0.01,
            )
        assert np.linalg.norm(err) < 0.015, (side, err)
        for j, x in zip(ids, d.qpos[qids]):
            target[r.names.index(m.mj_id2name(a, m.mjtObj.mjOBJ_JOINT, j))] = x
    init = r.target.copy()
    for i in range(5000):
        r.target[:] = init + (target - init) * min(1, (i + 1) / 4000)
        r.step()
    m.mj_forward(a, r.data)
    depth = 0.1034 if hand else 0.155
    half = 0.012 if hand else 0.021
    p0 = {
        s: r.data.site(s + "_flange").xpos
        + r.data.site(s + "_flange").xmat.reshape(3, 3) @ np.array([0, 0, depth])
        for s in ("left", "right")
    }
    root = E.parse(M / f"mfr3duo_{variant}.xml").getroot()
    key = root.find("keyframe/key")
    key.set(
        "qpos",
        key.get("qpos")
        + " "
        + " ".join(" ".join(map(str, [*p0[s], 1, 0, 0, 0])) for s in p0),
    )
    key.set("qvel", " ".join(["0"] * (a.nv + 12)))
    root.append(E.Element("include", file="scenes/floor.xml"))
    w = E.SubElement(root, "worldbody")
    for s, p in p0.items():
        top = p[2] - half
        for name, dx in [("support", 0), ("receiver", 0.24)]:
            E.SubElement(
                w,
                "geom",
                name=s + "_" + name,
                type="box",
                pos=f"{p[0] + dx} {p[1]} {top - 0.04}",
                size=".010 .010 .04" if not dx else ".055 .055 .04",
                friction=".8 .005 .0001",
                group="0",
                rgba=".4 .4 .4 1",
            )
        obj = E.SubElement(w, "body", name=s + "_object", pos=" ".join(map(str, p)))
        E.SubElement(obj, "freejoint", name=s + "_free")
        if shape == "box":
            size = f"{radius} {radius} {half}"
            inertia_tensor = (
                mass
                / 3
                * np.array([radius**2 + half**2, radius**2 + half**2, 2 * radius**2])
            )
        else:
            size = f"{radius} {half}"
            inertia_tensor = mass * np.array(
                [
                    (3 * radius**2 + 4 * half**2) / 12,
                    (3 * radius**2 + 4 * half**2) / 12,
                    radius**2 / 2,
                ]
            )
        E.SubElement(
            obj,
            "inertial",
            pos="0 0 0",
            mass=str(mass),
            diaginertia=" ".join(map(str, inertia_tensor)),
        )
        E.SubElement(
            obj,
            "geom",
            name=s + "_object_geom",
            type=shape,
            size=size,
            friction=f"{friction} .005 .0001",
            condim="4",
            group="0",
            rgba=".85 .4 .1 1",
        )
    path = tmp / "mjcf" / "fixture.xml"
    E.ElementTree(root).write(path)
    aa = m.MjModel.from_xml_path(str(path))
    rr = Robot(aa)
    dd = rr.data
    dd.qpos[: a.nq] = r.data.qpos
    dd.qvel[: a.nv] = 0
    rr.target = dd.qpos[rr.qids].copy()
    m.mj_forward(aa, dd)
    oids = {s: aa.body(s + "_object").id for s in p0}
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
                    if n.startswith(side) and (
                        "finger_tip_link" in n
                        or n.endswith(("leftfinger", "rightfinger"))
                    ):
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
    p = {x["phase"]: x for x in rows}
    metrics = {}
    for s in p0:

        def x(ph):
            return np.array(p[ph]["objects"][s]["pos"])

        def rel(ph):
            return np.array(p[ph]["objects"][s]["rel"])

        metrics[s] = {
            "lift_m": float(x("lift")[2] - x("close")[2]),
            "carry_m": float(np.linalg.norm((x("stop") - x("hold"))[:2])),
            "slip_m": float(np.linalg.norm(rel("stop") - rel("close"))),
            "place_xy_error_m": float(
                np.linalg.norm(x("released")[:2] - p0[s][:2] - [0.24, 0])
            ),
            "place_z_error_m": float(abs(x("released")[2] - p0[s][2])),
            "hold_contact_fraction": min(
                p[ph]["both"][s] / p[ph]["steps"]
                for ph in ("lift", "hold", "carry", "stop")
            ),
        }
    return metrics, rows


class GraspRegression(unittest.TestCase):
    def test_cylinder_grasp_both_tools(self):
        for variant, radius in (("vision_kit", 0.018), ("franka_hand", 0.016)):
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
