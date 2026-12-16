"""Bounded feedback motion and lift disturbance regressions. Run at repository root."""

import itertools
import json
import math

import mujoco as m
import numpy as np
from support.rmq_controller import FeedbackRobot

if not __debug__:
    raise RuntimeError("Python assertions must be enabled")


def pose(robot):
    m.mj_forward(robot.model, robot.data)
    b = robot.data.body("base_link")
    return b.xpos.copy(), b.xmat.reshape(3, 3).copy()


def stats(samples):
    near = np.abs(samples) >= 599.4
    clip = np.abs(samples) >= 600
    return dict(
        near=float(near.mean()),
        clipped_ms=int(sum(clip)),
        longest_ms=max(
            (len(list(group)) for flag, group in itertools.groupby(clip) if flag),
            default=0,
        ),
        peak_request=float(max(np.abs(samples))),
    )


def startup(variant, load, smooth):
    r = FeedbackRobot(m.MjModel.from_xml_path(f"mjcf/scene_{variant}.xml"), load)
    for j in range(r.model.njnt):
        if r.model.jnt_limited[j]:
            lo, hi = r.model.jnt_range[j]
            assert lo <= r.data.qpos[r.model.jnt_qposadr[j]] <= hi
    samples = []
    for tick in range(1500):
        if smooth:
            r.target[r.spine] = 0.05 * (
                1 - math.cos(math.pi * min((tick + 1) / 1000, 1))
            )
        r.step()
        samples.append(r.raw_force)
    result = stats(samples)
    print(
        json.dumps(dict(variant=variant, load=load, smooth=smooth, **result)),
        flush=True,
    )
    assert not any(w.number for w in r.data.warning)
    assert abs(r.data.qpos[r.qids[r.spine]] - 0.1) <= 0.005
    if smooth:
        assert result["clipped_ms"] == 0
    return r


def combined(variant, load, smooth):
    r = startup(variant, load, smooth)
    a, d = r.model, r.data

    def illegal():
        return [
            a.joint(j).name
            for j in range(a.njnt)
            if a.jnt_limited[j]
            and not (
                a.jnt_range[j, 0] - 1e-3
                <= d.qpos[a.jnt_qposadr[j]]
                <= a.jnt_range[j, 1] + 1e-3
            )
        ]

    init = illegal()
    qarm = r.target[r.arm].copy()
    r.ref_pose[:] = r.odom
    tick = 0
    # Same predeclared motion tolerances as the 27-case TMR proof, plus smooth bounded arm and lift motion.
    for cmd in (
        (0.2, 0, 0),
        (0, 0.2, 0),
        (0, 0, 0.3),
        (0.15, 0.1, 0.2),
        (-0.2, 0, 0),
        (0, 0, 0),
    ):
        requests = []
        p, R = pose(r)
        armerr = 0.0
        spineerr = 0.0
        speed = 0.0
        force = 0.0
        griperr = 0.0
        for _ in range(2000):
            tick += 1
            t = tick * 0.001
            r.target[r.spine] = 0.1 + 0.025 * (1 - math.cos(t * math.pi / 2))
            r.target[r.arm] = qarm + np.array(
                [0.06, 0.04, 0.04, 0.04, 0.03, 0.03, 0.03] * 2
            ) * math.sin(t * math.pi / 2)
            if r.grip:
                r.target[r.grip] = 0.1 * (1 - math.cos(t * math.pi / 2))
            r.step(cmd)
            requests.append(r.raw_force)
            armerr = max(
                armerr, float(np.max(abs(d.qpos[r.qids[r.arm]] - r.target[r.arm])))
            )
            spineerr = max(
                spineerr, abs(float(d.qpos[r.qids[r.spine]] - r.target[r.spine]))
            )
            speed = max(speed, abs(float(d.qvel[r.vids[r.spine]])))
            force = max(force, abs(float(d.actuator_force[r.spine])))
            if r.grip:
                griperr = max(
                    griperr,
                    float(np.max(abs(d.qpos[r.qids[r.grip]] - r.target[r.grip]))),
                )
        q, Q = pose(r)
        x = R.T @ (q - p)
        S = R.T @ Q
        yaw = math.atan2(S[1, 0], S[0, 0])
        vx, vy, w = cmd
        if abs(w) < 1e-12:
            goal = np.array([vx * 2, vy * 2])
        else:
            goal = np.array(
                [
                    (vx * math.sin(2 * w) - vy * (1 - math.cos(2 * w))) / w,
                    (vx * (1 - math.cos(2 * w)) + vy * math.sin(2 * w)) / w,
                ]
            )
        if not any(cmd):
            ok = np.linalg.norm(x[:2]) <= 0.03 and abs(yaw) <= 0.05
        elif abs(vx) + abs(vy) < 1e-12:
            ok = np.linalg.norm(x[:2]) <= 0.03 and abs(yaw - 2 * w) <= 0.06
        elif not w:
            ok = (
                abs(x[:2] @ goal / np.linalg.norm(goal) - np.linalg.norm(goal)) <= 0.04
                and abs((goal[0] * x[1] - goal[1] * x[0]) / np.linalg.norm(goal))
                <= 0.03
                and abs(yaw) <= 0.05
            )
        else:
            ok = np.linalg.norm(x[:2] - goal) <= 0.04 and abs(yaw - 2 * w) <= 0.04
        warnings = sum(i.number for i in d.warning)
        # arm/spine limits are separate bounded diagnostics, not a new hardware rating.
        budget = (6 * 0.1 + (6 * 1 + 3) * 0.1 * math.pi / 2) / 40
        result = stats(requests)
        passed = bool(
            ok
            and armerr <= 0.05
            and spineerr <= 0.02
            and speed <= 0.33
            and force <= 600.0001
            and r.max_steer <= 20
            and r.max_drive <= 20
            and not warnings
            and not init
            and not illegal()
            and griperr <= budget
            and result["near"] <= 0.05
        )
        print(
            json.dumps(
                dict(
                    variant=variant,
                    load=load,
                    command=cmd,
                    smooth_start=smooth,
                    arm_error=armerr,
                    spine_speed=speed,
                    spine_force=force,
                    passed=passed,
                    grip_error_rad=griperr,
                    spine_error=spineerr,
                    steer=r.max_steer,
                    **result,
                )
            ),
            flush=True,
        )
        assert passed, (variant, load, cmd)


def disturbance_case(load, direction, disturbance):
    r = FeedbackRobot(m.MjModel.from_xml_path("mjcf/scene_vision_kit.xml"))
    a, d = r.model, r.data
    i = r.spine
    qi = r.qids[i]
    vi = r.vids[i]
    b = a.body("franka_spine_mounting_point").id
    q0 = 0.2 if direction == 1 else 0.5
    r.target[i] = q0
    for _ in range(3500):
        r.step()
    if disturbance == "remove":
        d.xfrc_applied[b, 2] = -load * 9.81
    for _ in range(3000):
        r.step()
    err = []
    vel = []
    force = []
    for j in range(2500):
        t = (j + 1) * 0.001
        x = (
            0.3
            if t >= 1.5
            else 0.3 - 0.3 * (1.5 - t) ** 2
            if t > 1
            else 0.075 + 0.3 * (t - 0.5)
            if t >= 0.5
            else 0.3 * t * t
        )
        r.target[i] = q0 + direction * x
        if j == 750:
            d.xfrc_applied[b, 2] = -load * 9.81 if disturbance == "add" else 0.0
        r.step()
        err.append(abs(d.qpos[qi] - r.target[i]))
        vel.append(abs(d.qvel[vi]))
        force.append(abs(d.actuator_force[i]))
    w = sum(w.number for w in d.warning)
    sat = float(np.mean(np.array(force) >= 599.4))
    print(
        json.dumps(
            dict(
                load=load,
                direction=direction,
                disturbance=disturbance,
                peak_error=float(max(err)),
                end_error=float(err[-1]),
                peak_speed=float(max(vel)),
                peak_force=float(max(force)),
                sat=sat,
                warnings=w,
                passed=bool(
                    max(err) <= 0.02
                    and err[-1] <= 0.005
                    and max(vel) <= 0.33
                    and sat <= 0.05
                    and not w
                ),
            )
        ),
        flush=True,
    )
    assert (
        max(err) <= 0.02
        and err[-1] <= 0.005
        and max(vel) <= 0.33
        and sat <= 0.05
        and not w
    )


if __name__ == "__main__":
    for v, load in itertools.product(("base", "vision_kit"), (0, 10)):
        for smooth in (False, True):
            combined(v, load, smooth)
    for case in itertools.product((5, 10), (1, -1), ("add", "remove")):
        disturbance_case(*case)
