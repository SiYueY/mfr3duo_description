#!/usr/bin/env python3
"""Independent native physical motion regressions.

The controller is deliberately independent of the example, with steering
prealignment and explicit nominal force limits; no runtime joint resets.
"""

import argparse
import collections
import json
import math
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco as m
import numpy as np
import yaml
from support.mjcf_fixture import wheel_geometry

p = argparse.ArgumentParser()
p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
R = p.parse_args().package_root.resolve()
variants = ("base", "vision_kit")
refs = yaml.safe_load((R / "config/reference_state.yaml").read_text())[
    "reference_state"
]


def engine(v):
    """Historical PD and pre-steering probe, separate from the SV feedback controller."""
    a = m.MjModel.from_xml_path(str(R / "mjcf" / f"scene_{v}.xml"))
    u = E.parse(R / "urdf" / f"mfr3duo_{v}.urdf").getroot()

    def J(n):
        return m.mj_name2id(a, m.mjtObj.mjOBJ_JOINT, n)

    def A(n):
        return m.mj_name2id(a, m.mjtObj.mjOBJ_ACTUATOR, n + "_motor")

    bid = m.mj_name2id(a, m.mjtObj.mjOBJ_BODY, "base_link")
    qids = a.jnt_qposadr[a.actuator_trnid[:, 0]]
    vids = a.jnt_dofadr[a.actuator_trnid[:, 0]]
    names = [
        m.mj_id2name(a, m.mjtObj.mjOBJ_ACTUATOR, i).removesuffix("_motor")
        for i in range(a.nu)
    ]
    arm = [i for i, n in enumerate(names) if "fr3v2_1_joint" in n]
    grip = [i for i, n in enumerate(names) if "knuckle" in n]
    wheel = [A("tmrv0_2_joint_" + str(i)) for i in range(4)]
    si = A("franka_spine_vertical_joint")
    spq = qids[si]
    spd = vids[si]
    cap = a.actuator_ctrlrange[si, 1]

    def reset(height=0.0):
        d = m.MjData(a)
        d.qpos[:3] = [0, 0, 0.001]
        d.qpos[3:7] = [1, 0, 0, 0]
        for n, x in refs[v].items():
            d.qpos[a.jnt_qposadr[J(n)]] = x
        d.qpos[spq] = height
        for j in u.findall("joint"):
            mm = j.find("mimic")
            if mm is not None:
                d.qpos[a.jnt_qposadr[J(j.get("name"))]] = (
                    float(mm.get("offset", "0"))
                    + float(mm.get("multiplier", "1"))
                    * d.qpos[a.jnt_qposadr[J(mm.get("joint"))]]
                )
        m.mj_forward(a, d)
        return d, d.qpos[qids].copy()

    geometry = wheel_geometry(a, reset()[0], a.actuator_trnid[:, 0], wheel)

    def yaw(d):
        R = d.xmat[bid].reshape(3, 3)
        return math.atan2(R[1, 0], R[0, 0])

    def wrap(x):
        return math.atan2(math.sin(x), math.cos(x))

    def step(d, target, vv=(0, 0, 0), pre=False):
        for i in arm:
            d.ctrl[i] = target[i] + d.qfrc_bias[vids[i]] / a.actuator_gainprm[i, 0]
        d.ctrl[si] = np.clip(
            d.qfrc_bias[spd]
            + np.clip(2500 * (target[si] - d.qpos[spq]) - 180 * d.qvel[spd], -100, 100),
            -cap,
            cap,
        )
        for i in grip:
            d.ctrl[i] = target[i]
        for steer, drive, x, y, radius in geometry:
            vx, vy, w = vv
            xx = vx - w * y
            yy = vy + w * x
            angle = (
                math.atan2(yy, xx) if abs(xx) + abs(yy) > 1e-9 else d.qpos[qids[steer]]
            )
            speed = math.hypot(xx, yy) / radius
            err = wrap(angle - d.qpos[qids[steer]])
            if abs(err) > math.pi / 2:
                err = wrap(err + math.pi)
                speed = -speed
            d.ctrl[steer] = np.clip(
                100 * err - 12 * d.qvel[vids[steer]], *a.actuator_ctrlrange[steer]
            )
            ref = 0 if pre else speed * max(0, math.cos(err))
            d.ctrl[drive] = np.clip(
                8 * (ref - d.qvel[vids[drive]])
                + a.dof_damping[vids[drive]] * ref
                + (
                    a.dof_frictionloss[vids[drive]] * np.sign(ref)
                    if abs(ref) > 1e-6
                    else 0
                ),
                *a.actuator_ctrlrange[drive],
            )
        m.mj_step(a, d)

    def run(d, t, duration, vv=(0, 0, 0), pre=False, frames=None):
        for k in range(round(duration / a.opt.timestep)):
            step(d, t, vv, pre)
            if frames is not None and k % 40 == 0:
                frames.append(d.qpos.copy())

    def report(d, t, task, **extra):
        z = d.xmat[bid].reshape(3, 3)[2, 2]
        res = []
        for j in u.findall("joint"):
            mm = j.find("mimic")
            if mm is not None:
                res.append(
                    d.qpos[a.jnt_qposadr[J(j.get("name"))]]
                    - float(mm.get("offset", "0"))
                    - float(mm.get("multiplier", "1"))
                    * d.qpos[a.jnt_qposadr[J(mm.get("joint"))]]
                )
        contacts = collections.Counter()
        for c in d.contact:
            i, j = c.geom1, c.geom2
            if i < 0 or j < 0:
                continue
            bi, bj = a.geom_bodyid[i], a.geom_bodyid[j]
            if bi == 0 or bj == 0:
                continue
            contacts[
                "|".join(
                    sorted(
                        (
                            m.mj_id2name(a, m.mjtObj.mjOBJ_BODY, bi),
                            m.mj_id2name(a, m.mjtObj.mjOBJ_BODY, bj),
                        )
                    )
                )
            ] += 1
        out = {
            "variant": v,
            "cap_N": cap,
            "task": task,
            "time": float(d.time),
            "mass_kg": float(a.body_mass.sum()),
            "finite": bool(np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()),
            "warnings": sum(int(x.number) for x in d.warning),
            "tilt_deg": math.degrees(math.acos(np.clip(z, -1, 1))),
            "lift_m": float(d.qpos[spq]),
            "lift_force_N": float(d.actuator_force[si]),
            "arm_max_error_rad": float(np.max(abs(d.qpos[qids[arm]] - t[arm]))),
            "gripper_actual": d.qpos[qids[grip]].tolist(),
            "gripper_target": t[grip].tolist(),
            "mimic_max_error": float(max(map(abs, res), default=0)),
            "internal_contacts": dict(contacts),
            **extra,
        }
        print(json.dumps(out), flush=True)
        return out

    return dict(
        a=a,
        bid=bid,
        reset=reset,
        run=run,
        yaw=yaw,
        wrap=wrap,
        report=report,
        si=si,
        step=step,
        spq=spq,
        arm=arm,
        qids=qids,
        grip=grip,
    )


out = []
for v in variants:
    e = engine(v)
    a = e["a"]
    bid = e["bid"]
    for ph, cmd in [
        ("forward", (0.2, 0, 0)),
        ("lateral", (0, 0.2, 0)),
        ("yaw", (0, 0, 0.4)),
    ]:
        d, t = e["reset"](0.1)
        e["run"](d, t, 0.5)
        e["run"](d, t, 1, cmd, True)
        m.mj_forward(a, d)
        p = d.xpos[bid].copy()
        h = e["yaw"](d)
        e["run"](d, t, 2, cmd)
        m.mj_forward(a, d)
        disp = d.xpos[bid] - p
        dh = e["wrap"](e["yaw"](d) - h)
        e["run"](d, t, 0.5)
        m.mj_forward(a, d)
        x = e["report"](
            d,
            t,
            ph,
            displacement_m=disp.tolist(),
            yaw_rad=dh,
            stop_speed=float(np.linalg.norm(d.qvel[:2])),
        )
        assert x["warnings"] == 0 and x["finite"] and not x["internal_contacts"]
        if ph == "forward":
            assert 0.38 <= disp[0] <= 0.42 and abs(disp[1]) < 0.03 and abs(dh) < 0.08
        if ph == "lateral":
            assert 0.38 <= disp[1] <= 0.42 and abs(disp[0]) < 0.03 and abs(dh) < 0.08
        if ph == "yaw":
            assert abs(dh - 0.8) < 0.04 and np.linalg.norm(disp[:2]) < 0.03
        assert x["stop_speed"] < 0.005
        out.append(x)
    d, t = e["reset"](0.1)
    e["run"](d, t, 0.7)
    si = e["si"]
    for goal in (0.5, 0.827, 0.05):
        for k in range(round((abs(goal - t[si]) / 0.1 + 1) / a.opt.timestep)):
            t[si] += np.clip(goal - t[si], -0.1 * a.opt.timestep, 0.1 * a.opt.timestep)
            e["step"](d, t)
        x = e["report"](
            d,
            t,
            "lift",
            target_lift=goal,
            tracking_error_m=float(d.qpos[e["spq"]] - goal),
        )
        assert x["warnings"] == 0 and abs(x["tracking_error_m"]) < 0.002
        out.append(x)
    initial = t.copy()
    arm = e["arm"]
    qids = e["qids"]
    grip = e["grip"]
    mins = d.qpos[qids[arm]].copy()
    maxs = mins.copy()
    err = 0.0
    for k in range(round(6 / a.opt.timestep)):
        s = k * a.opt.timestep
        t[arm] = initial[arm] + np.array(
            [
                (0.06 + 0.005 * (i % 7))
                * math.sin(2 * math.pi * s / 3 + i * 0.45)
                * math.sin(math.pi * s / 6) ** 2
                for i in range(14)
            ]
        )
        if grip:
            t[grip] = 0.2 + 0.15 * math.sin(2 * math.pi * s / 3)
        e["step"](d, t)
        q = d.qpos[qids[arm]]
        mins = np.minimum(mins, q)
        maxs = np.maximum(maxs, q)
        err = max(err, float(np.max(abs(q - t[arm]))))
    t[arm] = initial[arm]
    e["run"](d, t, 1)
    x = e["report"](
        d, t, "all_axes", min_excursion_rad=float(min(maxs - mins)), peak_error_rad=err
    )
    assert (
        x["warnings"] == 0
        and x["min_excursion_rad"] > 0.08
        and err < 0.1
        and x["arm_max_error_rad"] < 0.01
    )
    out.append(x)

print("PASS", len(out))
