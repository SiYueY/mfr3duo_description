#!/usr/bin/env python3
"""Known-pose, free rigid shared-load regression on the frozen native model.
Run from a source or relocated install tree. All temporary scene files are
isolated. No changes to contact settings, no weld or pose injection during motion.
"""

import argparse
import json
import math
import sys
import tempfile
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco as m
import numpy as np


def qualify(P, fixture):
    M = P / "mjcf"
    (fixture / "mjcf").mkdir()
    for name in ("components", "variants", "meshes", "scenes"):
        (fixture / "mjcf" / name).symlink_to(M / name, target_is_directory=True)
    (fixture / "meshes").symlink_to(P / "meshes", target_is_directory=True)
    depth, half, close = 0.155, 0.025, 0.78
    mass, asym = 0.24, 0.0
    limits = {
        "lift_min_m": 0.08,
        "carry_min_m": 0.20,
        "max_hold_pitch_deg": 5.0,
        "max_place_xy_m": 0.015,
        "max_place_z_m": 0.003,
        "max_place_angle_deg": 2.0,
        "min_both_fraction": 0.99,
        "max_slip_m": 0.025,
    }
    sys.path.insert(0, str(P / "examples"))
    from mjcf_runtime import Robot

    a = m.MjModel.from_xml_path(str(M / "scene_vision_kit.xml"))
    r = Robot(a)
    r.target[r.spine] = 0.1
    for _ in range(1500):
        r.step()
    m.mj_forward(a, r.data)
    d = m.MjData(a)
    d.qpos[:] = r.data.qpos
    m.mj_forward(a, d)
    # Choose common horizontal approach and horizontal closing axis. Joint targets
    # are found on private IK data, then executed with finite force servo.
    Q = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float)
    assert np.linalg.det(Q) > 0
    target = {}
    for side in ("left", "right"):
        s = d.site(side + "_flange")
        desired = s.xpos.copy()
        desired[0] = 0.96
        desired[1] = 0.34 if side == "left" else -0.34
        desired[2] = 1.27
        indices = [a.joint(side + "_fr3v2_1_joint" + str(i)).id for i in range(1, 8)]
        qids = a.jnt_qposadr[indices]
        vids = a.jnt_dofadr[indices]
        qtar = np.zeros(4)
        m.mju_mat2Quat(qtar, Q.ravel())
        for it in range(400):
            m.mj_forward(a, d)
            s = d.site(side + "_flange")
            qcur = np.zeros(4)
            m.mju_mat2Quat(qcur, s.xmat)
            qinv = qcur.copy()
            qinv[1:] *= -1
            dq = np.zeros(4)
            m.mju_mulQuat(dq, qtar, qinv)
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
                a.jnt_range[indices, 0] + 0.01,
                a.jnt_range[indices, 1] - 0.01,
            )
        m.mj_forward(a, d)
        print(
            "IK",
            side,
            it,
            float(np.linalg.norm(err)),
            d.qpos[qids].tolist(),
            flush=True,
        )
        if np.linalg.norm(err) > 0.015:
            raise RuntimeError("IK failed")
        for j, x in zip(indices, d.qpos[qids]):
            target[m.mj_id2name(a, m.mjtObj.mjOBJ_JOINT, j)] = float(x)
    init = r.target.copy()
    g = init.copy()
    for n, x in target.items():
        g[r.names.index(n)] = x
    for i in range(5000):
        r.target[:] = init + (g - init) * min(1, (i + 1) / 4000)
        r.step()
    m.mj_forward(a, r.data)
    print(
        "physical alignment error",
        max(abs(r.data.qpos[r.qids[r.arm]] - g[r.arm])),
        flush=True,
    )
    fl = {}
    for side in ("left", "right"):
        s = r.data.site(side + "_flange")
        fl[side] = (s.xpos.copy(), s.xmat.reshape(3, 3).copy())
        print(side, fl[side], flush=True)
    p = {s: x + R @ np.array([0, 0, depth]) for s, (x, R) in fl.items()}
    # One rigid object with two 32mm graspable handles and a bridge in front.
    # No constraint attaches the object to the robot.
    mid = (p["left"] + p["right"]) / 2
    root = E.parse(M / "mfr3duo_vision_kit.xml").getroot()
    key = root.find("keyframe/key")
    key.set("qpos", key.get("qpos") + " " + " ".join(map(str, [*mid, 1, 0, 0, 0])))
    key.set("qvel", " ".join(["0"] * 48))
    root.append(E.Element("include", file="scenes/floor.xml"))
    w = E.SubElement(root, "worldbody")
    o = E.SubElement(w, "body", name="shared_load", pos=" ".join(map(str, mid)))
    E.SubElement(o, "freejoint", name="shared_load_free")
    # Geometric mass approximation: 2 x 0.08 kg handles and 0.08 kg bridge.
    width = abs(p["left"][1] - p["right"][1])
    parts = [
        (mass * (1 + asym) / 3, p["left"] - mid, np.array([0.016, 0.016, half])),
        (mass * (1 - asym) / 3, p["right"] - mid, np.array([0.016, 0.016, half])),
        (mass / 3, np.zeros(3), np.array([0.009, width / 2 - 0.017, 0.01])),
    ]
    com = sum(m0 * x for m0, x, h in parts) / mass
    inertia_tensor = np.zeros((3, 3))
    for m0, x, h in parts:
        delta = x - com
        inertia_tensor += np.diag(
            m0
            / 3
            * np.array(
                [h[1] ** 2 + h[2] ** 2, h[0] ** 2 + h[2] ** 2, h[0] ** 2 + h[1] ** 2]
            )
        ) + m0 * (delta @ delta * np.eye(3) - np.outer(delta, delta))
    E.SubElement(
        o,
        "inertial",
        pos=" ".join(map(str, com)),
        mass=str(mass),
        fullinertia=" ".join(
            map(
                str,
                [
                    inertia_tensor[0, 0],
                    inertia_tensor[1, 1],
                    inertia_tensor[2, 2],
                    inertia_tensor[0, 1],
                    inertia_tensor[0, 2],
                    inertia_tensor[1, 2],
                ],
            )
        ),
    )

    for s, z in p.items():
        rel = z - mid
        E.SubElement(
            o,
            "geom",
            name=s + "_handle",
            type="box",
            pos=" ".join(map(str, rel)),
            size=f".016 .016 {half}",
            rgba=".85 .35 .1 1",
            friction="1 .005 .0001",
            condim="4",
            group="0",
        )

        top = z[2] - half
        E.SubElement(
            w,
            "geom",
            name=s + "_support",
            type="box",
            pos=f"{z[0]} {z[1]} {top - 0.04}",
            size=".012 .012 .04",
            rgba=".25 .25 .25 1",
            group="0",
        )
        E.SubElement(
            w,
            "geom",
            name=s + "_receiver",
            type="box",
            pos=f"{z[0] + 0.24} {z[1]} {top - 0.04}",
            size=".065 .055 .04",
            rgba=".4 .4 .4 1",
            group="0",
        )
    E.SubElement(
        o,
        "geom",
        name="bridge",
        type="box",
        pos="0 0 0",
        size=f".009 {width / 2 - 0.017} .01",
        rgba=".7 .45 .15 1",
        friction="1 .005 .0001",
        condim="4",
        group="0",
    )
    # Center of mass is forward of handle supports; add bridge support so the
    # load starts statically stable, not already tipping off its fixture.
    for name, dx in [("bridge_support", 0.0), ("bridge_receiver", 0.24)]:
        E.SubElement(
            w,
            "geom",
            name=name,
            type="box",
            pos=f"{mid[0] + dx} {mid[1]} {mid[2] - half - 0.04}",
            size=".02 .045 .04",
            rgba=".3 .3 .3 1",
            friction=".8 .005 .0001",
            group="0",
        )
    path = fixture / "mjcf/scene.xml"
    E.ElementTree(root).write(path)
    aa = m.MjModel.from_xml_path(str(path))
    rr = Robot(aa)
    dd = rr.data
    dd.qpos[: a.nq] = r.data.qpos
    dd.qvel[: a.nv] = 0
    rr.target = dd.qpos[rr.qids].copy()
    m.mj_forward(aa, dd)
    oid = aa.body("shared_load").id
    rows = []
    samples = []

    def segment(label, duration, g=None, v=0):
        start = rr.target.copy()
        both = {"left": 0, "right": 0}
        peaks = {"left": 0.0, "right": 0.0}
        for i in range(round(duration * 1000)):
            if g is not None:
                rr.target[:] = start + (g - start) * min(
                    1, (i + 1) / max(1, duration * 1000 - 500)
                )
            rr.step((v, 0.0, 0.0))
            hits = {"left": set(), "right": set()}
            wrenches = {s: np.zeros(6) for s in hits}
            points = {s: [] for s in hits}
            normal = {s: 0.0 for s in hits}
            tangent = {s: 0.0 for s in hits}
            ratios = {s: [] for s in hits}
            for j in range(dd.ncon):
                c = dd.contact[j]
                b1, b2 = aa.geom_bodyid[c.geom1], aa.geom_bodyid[c.geom2]
                if oid not in (b1, b2):
                    continue
                geom = c.geom2 if b1 == oid else c.geom1
                name = m.mj_id2name(aa, m.mjtObj.mjOBJ_GEOM, geom)
                if "finger_tip" not in name:
                    continue
                side = name.split("_")[0]
                hits[side].add(name)
                f = np.zeros(6)
                m.mj_contactForce(aa, dd, j, f)
                peaks[side] = max(peaks[side], float(f[0]))
                # contact wrench on object, expressed in world about object's center of mass.
                rot = c.frame.reshape(3, 3).T
                sign = 1 if b2 == oid else -1
                force = sign * (rot @ f[:3])
                torque = sign * (rot @ f[3:]) + np.cross(c.pos - dd.xipos[oid], force)
                normal[side] += f[0]
                tangent[side] += np.linalg.norm(f[1:3])
                if f[0] > 1e-3:
                    ratios[side].append(float(np.linalg.norm(f[1:3]) / f[0]))
                wrenches[side] += np.r_[force, torque]
                points[side].append(
                    (c.pos - dd.site(side + "_flange").xpos)
                    @ dd.site(side + "_flange").xmat.reshape(3, 3)
                )

            for s in both:
                both[s] += len(hits[s]) >= 2
            if i % 50 == 0:
                samples.append(
                    {
                        "phase": label,
                        "time": float(dd.time),
                        "wrenches": {s: w.tolist() for s, w in wrenches.items()},
                        "points": {
                            s: np.asarray(p).tolist() for s, p in points.items()
                        },
                        "normal": normal,
                        "tangent": tangent,
                        "friction_ratio": ratios,
                        "object_pos": dd.xpos[oid].tolist(),
                        "object_quat": dd.xquat[oid].tolist(),
                        "relative": {
                            s: (
                                dd.site(s + "_flange").xmat.reshape(3, 3).T
                                @ (dd.xpos[oid] - dd.site(s + "_flange").xpos)
                            ).tolist()
                            for s in hits
                        },
                    }
                )
        m.mj_forward(aa, dd)
        out = {
            "phase": label,
            "steps": round(duration * 1000),
            "both_pad_steps": both,
            "object_position": dd.xpos[oid].tolist(),
            "object_quat": dd.xquat[oid].tolist(),
            "warnings": sum(int(x.number) for x in dd.warning),
            "max_contact_force": peaks,
        }
        rows.append(out)
        print(out, flush=True)

    phases = [
        ("settle", 0.4, 0.0, None),
        ("close", 2.0, 0.0, close),
        ("lift", 2.0, 0.0, 0.22),
        ("hold", 1.0, 0.0, None),
        ("carry", 2.4, 0.1, None),
        ("stop", 0.7, 0.0, None),
        ("lower", 2.0, 0.0, 0.1),
        ("open", 1.6, 0.0, 0.0),
        ("released", 1.0, 0.0, None),
    ]
    for ph, dur, v, goal in phases:
        g = None
        if goal is not None:
            g = rr.target.copy()
            g[rr.grip if ph in ("close", "open") else rr.spine] = goal
        segment(ph, dur, g, v)
    p0 = {x["phase"]: x for x in rows}

    def pos(ph):
        return np.asarray(p0[ph]["object_position"])

    def ang(q):
        return 2 * math.degrees(math.acos(min(1.0, abs(q[0]))))

    hold = [x for x in samples if x["phase"] in ("lift", "hold", "carry", "stop")]
    hs = [x for x in samples if x["phase"] == "hold"][-10:]
    norm = np.array([[x["normal"][side] for side in ("left", "right")] for x in hs])
    w = np.array([[x["wrenches"][side] for side in ("left", "right")] for x in hs])
    start = next(x for x in reversed(samples) if x["phase"] == "close")
    end = next(x for x in reversed(samples) if x["phase"] == "stop")
    metrics = {
        "mass_kg": mass,
        "asymmetry": asym,
        "com_m": com.tolist(),
        "lift_m": float(pos("lift")[2] - pos("close")[2]),
        "carry_m": float(np.linalg.norm((pos("stop") - pos("hold"))[:2])),
        "peak_object_angle_deg": max(ang(x["object_quat"]) for x in hold),
        "stop_angle_deg": ang(p0["stop"]["object_quat"]),
        "place_xy_error_m": float(
            np.linalg.norm(pos("released")[:2] - mid[:2] - [0.24, 0])
        ),
        "place_z_error_m": float(abs(pos("released")[2] - mid[2])),
        "place_angle_deg": ang(p0["released"]["object_quat"]),
        "contact_fraction": min(
            p0[ph]["both_pad_steps"][side] / p0[ph]["steps"]
            for side in ("left", "right")
            for ph in ("lift", "hold", "carry", "stop")
        ),
        "slip_m": max(
            float(
                np.linalg.norm(
                    np.array(end["relative"][s]) - np.array(start["relative"][s])
                )
            )
            for s in ("left", "right")
        ),
        "mean_normal_load_N": norm.mean(0).tolist(),
        "mean_vertical_support_N": w[:, :, 2].mean(0).tolist(),
        "static_weight_error_N": abs(float(w[:, :, 2].mean(0).sum()) - mass * 9.81),
        "warnings": sum(int(x.number) for x in dd.warning),
        "thresholds": limits,
    }
    metrics["pass"] = (
        metrics["lift_m"] >= limits["lift_min_m"]
        and metrics["carry_m"] >= limits["carry_min_m"]
        and metrics["peak_object_angle_deg"] <= limits["max_hold_pitch_deg"]
        and metrics["place_xy_error_m"] <= limits["max_place_xy_m"]
        and metrics["place_z_error_m"] <= limits["max_place_z_m"]
        and metrics["place_angle_deg"] <= limits["max_place_angle_deg"]
        and metrics["contact_fraction"] >= limits["min_both_fraction"]
        and metrics["slip_m"] <= limits["max_slip_m"]
        and not metrics["warnings"]
    )
    print(
        "RESULT",
        json.dumps({k: v for k, v in metrics.items() if k != "rt"}),
        flush=True,
    )

    assert metrics["pass"], metrics


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument(
        "--package-root", type=Path, default=Path(__file__).resolve().parents[1]
    )
    with tempfile.TemporaryDirectory(prefix="mfr3duo-shared-") as tmp:
        qualify(p.parse_args().package_root.resolve(), Path(tmp))
