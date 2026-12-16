"""Bilateral force proxy, grip stability and injected contact faults."""

import argparse
import json
import tempfile
from pathlib import Path

import mujoco as m
import numpy as np
from support.grasp_scene import measure, prepare
from support.rmq_controller import FeedbackRobot


def trial(tmp, force_goal, inject, archived=False):
    rr, oids, p0 = prepare(
        Path.cwd(), tmp, "vision_kit", "cylinder", 0.24, 0.018, 0.5, FeedbackRobot
    )
    aa, dd = rr.model, rr.data
    rows = []
    ctrl = {s: 0.0 for s in p0}
    filtered = {s: 0.0 for s in p0}
    grip_index = {
        side: aa.actuator(f"{side}_robotiq_85_left_knuckle_joint_motor").id
        for side in p0
    }
    assert set(grip_index.values()) == set(rr.grip)
    trace = {s: [] for s in p0}
    ready_count = {s: 0 for s in p0}
    peak = {s: 0.0 for s in p0}
    raw = {s: 0.0 for s in p0}
    first_contact = {s: 0.0 for s in p0}
    lost = {s: 0 for s in p0}
    fault = {s: False for s in p0}
    ready_time = None
    fault_phase = None
    fault_time = None
    desired_force = min(force_goal, 220.0)

    # Retain the acceptance target. Allocate the existing 10% hold band
    # below the absolute guard, and scale the 20 N handoff torque by request.
    setpoint = desired_force if archived else min(desired_force, 230 / 1.10)
    handoff = 1.5 if force_goal <= 20 else 50.0
    if not archived:
        handoff = min(handoff, 1.5 * desired_force / 20)
    effort = {s: 0.0 for s in p0}
    active = {s: False for s in p0}
    rr.effort = {}
    saved = {
        i: (
            aa.actuator_gainprm[i].copy(),
            aa.actuator_biasprm[i].copy(),
            aa.actuator_ctrlrange[i].copy(),
        )
        for i in rr.grip
    }

    def segment(label, duration, goal=None, v=0.0):
        nonlocal ready_time, fault_time, fault_phase
        init = rr.target.copy()
        both = {s: 0 for s in p0}
        forces = {s: 0.0 for s in p0}
        for k in range(round(duration * 1000)):
            if goal is not None:
                rr.target[:] = init + (goal - init) * min(
                    1, (k + 1) / max(1, duration * 1000 - 500)
                )
            if label in ("close", "lift", "hold", "carry", "stop", "lower"):
                for side in p0:
                    # An engine-contact force proxy, not a hardware sensor.
                    gi = grip_index[side]
                    if not active[side] and (
                        filtered[side] >= 1.0
                        or (force_goal <= 20 and first_contact[side] >= 0.5)
                    ):
                        active[side] = True
                        effort[side] = float(
                            np.clip(
                                dd.actuator_force[gi],
                                0,
                                handoff,
                            )
                        )
                        aa.actuator_gainprm[gi, 0] = 1.0
                        aa.actuator_biasprm[gi, 1] = 0.0
                        aa.actuator_ctrlrange[gi] = [-50, 50]
                    if active[side]:
                        if fault[side]:
                            effort[side] = 0.0
                        else:
                            rate = np.clip(0.25 * (setpoint - filtered[side]), -50, 50)
                            if raw[side] > min(230.0, desired_force * 1.15):
                                rate = min(rate, -50.0)
                            effort[side] = float(
                                np.clip(effort[side] + rate * 0.001, 0, 50)
                            )
                        # Keep the mechanical endpoint protected if the object is lost.
                        command_effort = effort[side]
                        if force_goal <= 20 and not fault[side]:
                            command_effort = float(
                                np.clip(
                                    effort[side]
                                    + 0.04 * (desired_force - filtered[side])
                                    - 0.03 * max(0.0, raw[side] - desired_force),
                                    0,
                                    50,
                                )
                            )
                        rr.effort[gi] = (
                            command_effort if dd.qpos[rr.qids[gi]] < 0.79 else 0.0
                        )
                    else:
                        ctrl[side] = float(
                            np.clip(
                                ctrl[side]
                                + (0.12 if force_goal <= 20 else 0.4) * 0.001,
                                0,
                                0.8,
                            )
                        )
                        rr.target[gi] = ctrl[side]
            else:
                for gi in rr.grip:
                    if gi in rr.effort:
                        (
                            aa.actuator_gainprm[gi],
                            aa.actuator_biasprm[gi],
                            aa.actuator_ctrlrange[gi],
                        ) = saved[gi]
                rr.effort.clear()
            if (
                inject in ("natural", "carry_loss")
                and label == ("carry" if inject == "carry_loss" else "hold")
                and k == 500
            ):
                for b in oids.values():
                    dd.xfrc_applied[b, 2] = -100.0
            if (inject == "loss" and label == "hold" and k == 500) or (
                inject == "empty" and label == "close" and k == 0
            ):
                for side, b in oids.items():
                    for geom in range(aa.ngeom):
                        if aa.geom_bodyid[geom] == b:
                            aa.geom_contype[geom] = 0
                            aa.geom_conaffinity[geom] = 0
            rr.step((v if not any(fault.values()) else 0.0, 0, 0))
            jaw = {s: {} for s in p0}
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
                        jaw[side][n] = jaw[side].get(n, 0.0) + float(f[0])
            for s in p0:
                both[s] += len(hits[s]) == 2
                proxy = (
                    float(np.mean(list(jaw[s].values()))) if len(jaw[s]) == 2 else 0.0
                )
                filtered[s] += 0.05 * (proxy - filtered[s])
                raw[s] = proxy
                first_contact[s] = max(jaw[s].values(), default=0.0)
                if proxy > peak[s]:
                    peak[s] = proxy
                if label == "close":
                    ready_count[s] = (
                        ready_count[s] + 1
                        if len(hits[s]) == 2
                        and abs(filtered[s] - desired_force)
                        <= max(2, 0.05 * desired_force)
                        else 0
                    )
                if label in ("lift", "hold", "carry", "stop", "lower") and active[s]:
                    lost[s] = lost[s] + 1 if len(hits[s]) < 2 else 0
                    if lost[s] >= 30:
                        fault[s] = True
                        if fault_time is None:
                            fault_time = k
                            fault_phase = label

                if label == "hold":
                    trace[s].append(proxy)
            if any(fault.values()):
                break
            if label == "close" and min(ready_count.values()) >= 100:
                ready_time = (k + 1) * 0.001
                break
        m.mj_forward(aa, dd)
        row = {
            "phase": label,
            "steps": k + 1,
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
        assert row["warnings"] == 0

    segment("settle", 0.4)
    g = rr.target.copy()
    g[rr.grip] = 0.64
    segment("close", 8, g)
    if ready_time is None:
        assert inject == "empty" and not any(active.values())
        rr.target[rr.grip] = 0
        rr.target[rr.spine] = dd.qpos[rr.qids[rr.spine]]
        for _ in range(1000):
            rr.step()
        assert not any(w.number for w in dd.warning) and not np.any(rr.cmd)
        return dict(fault="readiness_timeout", lift_started=False)
    for label, duration, goal, speed in [
        ("lift", 2, 0.22, 0),
        ("hold", 1, None, 0),
        ("carry", 2.4, None, 0.1),
        ("stop", 0.7, None, 0),
        ("lower", 4 if force_goal <= 20 else 2, 0.1, 0),
    ]:
        g = rr.target.copy()
        if goal is not None:
            g[rr.spine] = goal
        segment(label, duration, g if goal is not None else None, speed)
        if any(fault.values()):
            assert inject in ("natural", "loss", "carry_loss")
            assert fault_phase == ("carry" if inject == "carry_loss" else "hold")
            ms = fault_time - 500 + 1
            rr.target[rr.spine] = dd.qpos[rr.qids[rr.spine]]
            rr.effort = {gi: 0.0 for gi in rr.grip}
            for _ in range(100):
                rr.step()
            assert 30 <= ms <= 100 and not any(w.number for w in dd.warning)
            assert not np.any(rr.cmd) and max(abs(dd.actuator_force[rr.grip])) < 0.01
            return dict(fault="contact_loss", phase=label, detect_ms=ms)
    assert not inject
    g = rr.target.copy()
    g[rr.grip] = 0
    segment("open", 1.6, g)
    segment("released", 1)
    for gi in rr.grip:
        np.testing.assert_equal(aa.actuator_gainprm[gi], saved[gi][0])
        np.testing.assert_equal(aa.actuator_biasprm[gi], saved[gi][1])
        np.testing.assert_equal(aa.actuator_ctrlrange[gi], saved[gi][2])
    metrics, _ = measure(rows, p0)
    assert all(
        x["lift_m"] >= 0.08
        and x["carry_m"] >= 0.20
        and x["slip_m"] <= 0.01
        and x["place_xy_error_m"] <= 0.015
        and x["place_z_error_m"] <= 0.003
        and x["hold_contact_fraction"] >= 0.99
        for x in metrics.values()
    ), metrics
    assert all(len(v) == 1000 for v in trace.values())
    mean = {s: float(np.mean(v[500:])) for s, v in trace.items()}
    assert all(
        abs(v - desired_force) <= max(2, 0.1 * desired_force) for v in mean.values()
    )
    limit = 25 if force_goal == 20 else min(230, 1.15 * desired_force)
    return dict(
        ready_s=ready_time,
        internal_setpoint=setpoint,
        handoff_cap=handoff,
        metrics=metrics,
        mean=mean,
        peak=peak,
        peak_limit=limit,
        peak_pass=bool(max(peak.values()) <= limit),
    )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Python assertions required")
    parser = argparse.ArgumentParser()
    parser.add_argument("--archived", action="store_true")
    args = parser.parse_args()
    failures = []
    cases = [(v, None) for v in (20, 30, 60, 120, 180, 220, 235)] + [
        (20, "natural"),
        (60, "loss"),
        (60, "carry_loss"),
        (60, "empty"),
    ]
    for goal, inject in cases:
        with tempfile.TemporaryDirectory() as tmp:
            result = trial(Path(tmp), goal, inject, args.archived)
        print(json.dumps(dict(goal=goal, inject=inject, **result)), flush=True)
        if not result.get("peak_pass", True):
            failures.append(goal)
    if failures:
        raise SystemExit(f"peak screen failed: {failures}")
