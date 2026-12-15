#!/usr/bin/env python3
"""Finite CPU qualification consumer; not a public runtime or hardware driver."""

import argparse
import json
import math
import queue
import threading
import time
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]


class Robot:
    """Single writer of native integration state. Named native resource bindings."""

    def __init__(self, model):
        if mj.__version__ != "3.17.0":
            raise ValueError("reference consumer requires MuJoCo 3.17.0")
        if not math.isclose(model.opt.timestep, 0.001, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("reference consumer requires a 1 ms physics timestep")
        self.model = model
        self.data = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, self.data, model.key("reference").id)
        if not np.all(model.actuator_trntype == mj.mjtTrn.mjTRN_JOINT):
            raise ValueError("reference consumer requires joint actuators only")
        self.jids = model.actuator_trnid[:, 0].copy()
        if len(set(self.jids)) != len(self.jids) or any(j < 0 for j in self.jids):
            raise ValueError(
                "reference consumer requires distinct named joint actuators"
            )
        if any(
            int(model.jnt_type[j])
            not in (int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE))
            for j in self.jids
        ):
            raise ValueError("reference consumer requires one-DOF joint actuators")
        self.qids = model.jnt_qposadr[self.jids]
        self.vids = model.jnt_dofadr[self.jids]
        self.names = [
            mj.mj_id2name(model, mj.mjtObj.mjOBJ_JOINT, int(j)) for j in self.jids
        ]
        required = (
            {f"tmrv0_2_joint_{i}" for i in range(4)}
            | {"franka_spine_vertical_joint"}
            | {
                f"{side}_fr3v2_1_joint{i}"
                for side in ("left", "right")
                for i in range(1, 8)
            }
        )
        tools = [
            set(),
            {f"{side}_robotiq_85_left_knuckle_joint" for side in ("left", "right")},
        ]
        if not required <= set(self.names) or set(self.names) - required not in tools:
            raise ValueError(
                "reference consumer requires a supported MFR3Duo actuator layout"
            )
        self.arm = [
            self.names.index(f"{side}_fr3v2_1_joint{i}")
            for side in ("left", "right")
            for i in range(1, 8)
        ]
        self.grip = [i for i, n in enumerate(self.names) if "knuckle" in n]
        self.spine = self.names.index("franka_spine_vertical_joint")
        self.wheel = [self.names.index(f"tmrv0_2_joint_{i}") for i in range(4)]
        self.target = self.data.qpos[self.qids].copy()
        # The finite test controller uses torque motors and position servos with
        # unit joint transmission. A matching joint name alone is insufficient.
        for i in range(model.nu):
            gain = model.actuator_gainprm[i, 0]
            bias = model.actuator_biasprm[i, :3]
            common = (
                model.actuator_dyntype[i] == mj.mjtDyn.mjDYN_NONE
                and model.actuator_gaintype[i] == mj.mjtGain.mjGAIN_FIXED
                and np.array_equal(model.actuator_gear[i], [1, 0, 0, 0, 0, 0])
            )
            if i in self.arm or i in self.grip:
                valid = (
                    model.actuator_biastype[i] == mj.mjtBias.mjBIAS_AFFINE
                    and np.isfinite(gain)
                    and gain > 0
                    and np.isfinite(bias).all()
                    and np.isclose(bias[0], 0)
                    and np.isclose(bias[1], -gain)
                    and bias[2] <= 0
                    and model.actuator_forcelimited[i]
                )
            else:
                valid = (
                    model.actuator_biastype[i] == mj.mjtBias.mjBIAS_NONE
                    and np.isclose(gain, 1)
                    and model.actuator_ctrllimited[i]
                    and np.isfinite(model.actuator_ctrlrange[i]).all()
                    and model.actuator_ctrlrange[i, 0]
                    < 0
                    < model.actuator_ctrlrange[i, 1]
                )
            if not common or not valid:
                raise ValueError(f"unsupported actuator semantics: {self.names[i]}")
        self.arm_gains = model.actuator_gainprm[self.arm, 0].copy()
        self.position_indices = np.asarray([self.spine, *self.arm, *self.grip])
        position_joints = self.jids[self.position_indices]
        if not np.all(model.jnt_limited[position_joints]):
            raise ValueError("qualification position joints must have finite limits")
        self.position_ranges = model.jnt_range[position_joints].copy()
        if not np.isfinite(self.position_ranges).all():
            raise ValueError("qualification position joints must have finite limits")
        self.robot_bodies = set()
        for b in range(1, model.nbody):
            p = b
            while p and p != model.body("base_link").id:
                p = int(model.body_parentid[p])
            if p:
                self.robot_bodies.add(b)
        mj.mj_forward(model, self.data)
        base = self.data.body("base_link")
        self.wheel_geometry = []
        for si, di in (self.wheel[:2], self.wheel[2:]):
            offset = base.xmat.reshape(3, 3).T @ (
                self.data.xanchor[self.jids[si]] - base.xpos
            )
            body = model.jnt_bodyid[self.jids[di]]
            wheels = [
                g
                for g in range(model.ngeom)
                if model.geom_bodyid[g] == body
                and model.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER
                and model.geom_contype[g] != 0
            ]
            if len(wheels) != 1 or model.geom_size[wheels[0], 0] <= 0:
                raise ValueError(f"missing unique collision wheel: {self.names[di]}")
            self.wheel_geometry.append(
                (si, di, *offset[:2], model.geom_size[wheels[0], 0])
            )

    def step(self, velocity=(0.0, 0.0, 0.0)):
        a, d, t = self.model, self.data, self.target
        v = np.asarray(velocity, dtype=float)
        if v.shape != (3,) or not np.isfinite(v).all():
            raise ValueError("base velocity must contain three finite values")
        if t.shape != (a.nu,) or not np.isfinite(t).all():
            raise ValueError(
                "joint target must contain finite values for all actuators"
            )
        targets = t[self.position_indices]
        if np.any(targets < self.position_ranges[:, 0] - 1e-9) or np.any(
            targets > self.position_ranges[:, 1] + 1e-9
        ):
            raise ValueError("joint target outside model position range")
        for i, gain in zip(self.arm, self.arm_gains):
            d.ctrl[i] = t[i] + d.qfrc_bias[self.vids[i]] / gain
        i = self.spine
        d.ctrl[i] = np.clip(
            d.qfrc_bias[self.vids[i]]
            + np.clip(
                2500 * (t[i] - d.qpos[self.qids[i]]) - 180 * d.qvel[self.vids[i]],
                -100,
                100,
            ),
            *a.actuator_ctrlrange[i],
        )
        for i in self.grip:
            d.ctrl[i] = t[i]
        for si, di, x, y, radius in self.wheel_geometry:
            vx, vy, w = v
            xx, yy = vx - w * y, vy + w * x
            angle = (
                math.atan2(yy, xx)
                if abs(xx) + abs(yy) > 1e-9
                else d.qpos[self.qids[si]]
            )
            speed = math.hypot(xx, yy) / radius

            def wrap(x):
                return math.atan2(math.sin(x), math.cos(x))

            err = wrap(angle - d.qpos[self.qids[si]])
            if abs(err) > math.pi / 2:
                err = wrap(err + math.pi)
                speed = -speed
            d.ctrl[si] = np.clip(
                100 * err - 12 * d.qvel[self.vids[si]], *a.actuator_ctrlrange[si]
            )
            ref = speed * max(0, math.cos(err))
            d.ctrl[di] = np.clip(
                8 * (ref - d.qvel[self.vids[di]])
                + a.dof_damping[self.vids[di]] * ref
                + a.dof_frictionloss[self.vids[di]] * np.sign(ref),
                *a.actuator_ctrlrange[di],
            )
        mj.mj_step(a, d)

    def external_effort(self):
        """Engine ground truth: robot/environment contacts and applied body wrenches.
        Excludes robot-internal contacts, gravity, actuation and equality forces.
        qfrc_applied is separate direct generalized loading; report it separately.
        """
        a, d = self.model, self.data
        out = np.zeros(a.nv)
        contact = np.zeros(a.nv)
        f = np.zeros(6)
        for b in self.robot_bodies:
            w = d.xfrc_applied[b]
            if np.any(w):
                mj.mj_applyFT(a, d, w[:3], w[3:], d.xipos[b], b, out)
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 < 0 or c.geom2 < 0:
                continue
            b1, b2 = int(a.geom_bodyid[c.geom1]), int(a.geom_bodyid[c.geom2])
            if (b1 in self.robot_bodies) == (b2 in self.robot_bodies):
                continue
            mj.mj_contactForce(a, d, i, f)
            # MuJoCo contact frame normal from geom1 toward geom2; force on geom2.
            b = b2 if b2 in self.robot_bodies else b1
            sign = 1.0 if b == b2 else -1.0
            rot = c.frame.reshape(3, 3).T
            mj.mj_applyFT(
                a, d, sign * (rot @ f[:3]), sign * (rot @ f[3:]), c.pos, b, contact
            )
        return out + contact, out, contact

    def state(self):
        a, d = self.model, self.data
        out, applied, contact = self.external_effort()
        values = {}
        for i in range(a.nsensor):
            n = mj.mj_id2name(a, mj.mjtObj.mjOBJ_SENSOR, i)
            if n.startswith("imu_"):
                continue
            values[n] = d.sensordata[
                a.sensor_adr[i] : a.sensor_adr[i] + a.sensor_dim[i]
            ].copy()
        values["external_arm_torque_ground_truth"] = out[self.vids[self.arm]].copy()
        values["external_arm_applied_torque"] = applied[self.vids[self.arm]].copy()
        values["external_arm_contact_torque"] = contact[self.vids[self.arm]].copy()
        values["direct_generalized_arm_loading"] = d.qfrc_applied[
            self.vids[self.arm]
        ].copy()
        return values


def due(tick, hz):
    return hz > 0 and (tick == 0 or tick * hz // 1000 > (tick - 1) * hz // 1000)


def run(
    robot,
    profile,
    sensors,
    seconds,
    output,
    *,
    seed=17,
    unpaced=False,
    command=None,
    worker_timeout=60.0,
):
    """Bounded camera queue, integration snapshot, distinct capture/delivery times.
    command(robot, tick) optionally changes target and returns base velocity.
    """
    a, d = robot.model, robot.data
    if (
        not math.isfinite(seconds)
        or seconds < 0.001
        or seconds > 60.0
        or not math.isclose(
            seconds * 1000, round(seconds * 1000), abs_tol=1e-7, rel_tol=0.0
        )
    ):
        raise ValueError("duration must be 0.001–60 s in integral 1 ms steps")
    if not math.isfinite(worker_timeout) or worker_timeout <= 0:
        raise ValueError("worker_timeout must be finite and positive")
    if not math.isclose(a.opt.timestep, 0.001, abs_tol=1e-12, rel_tol=0.0):
        raise ValueError("reference consumer requires a 1 ms physics timestep")
    for k in ("state_hz", "imu_hz", "lidar_hz", "camera_hz"):
        if type(profile[k]) is not int or not 0 <= profile[k] <= 1000:
            raise ValueError(f"invalid sample rate: {k}")
    if not 0 < profile["image_scale"] <= 1:
        raise ValueError("image_scale must be in (0, 1]")
    output = Path(output)
    rng = np.random.default_rng(seed)
    cams = [
        s
        for dev in sensors["devices"]
        if dev["type"] == "camera"
        and ("*" in profile["camera_devices"] or dev["id"] in profile["camera_devices"])
        for s in dev["streams"]
    ]
    if not profile["camera_hz"]:
        cams = []
    elif not cams or any(
        mj.mj_name2id(a, mj.mjtObj.mjOBJ_CAMERA, s["frame_id"]) < 0 for s in cams
    ):
        raise ValueError("camera profile is incompatible with this model")
    devices = {dev["id"] for dev in sensors["devices"] if dev["type"] == "camera"}
    if set(profile["camera_devices"]) - devices - {"*"}:
        raise ValueError("unknown camera device in profile")
    lidars = [
        s
        for dev in sensors["devices"]
        if dev["type"] == "lidar"
        for s in dev["streams"]
        if mj.mj_name2id(a, mj.mjtObj.mjOBJ_SITE, s["frame_id"] + "_measurement") >= 0
    ]
    imu = next(
        s for dev in sensors["devices"] if dev["type"] == "imu" for s in dev["streams"]
    )
    if profile["lidar_hz"] and len(lidars) != sum(
        len(dev["streams"]) for dev in sensors["devices"] if dev["type"] == "lidar"
    ):
        raise ValueError("lidar profile is incompatible with this model")
    if profile["imu_hz"] and any(
        mj.mj_name2id(a, mj.mjtObj.mjOBJ_SENSOR, n) < 0
        for n in ("imu_specific_force", "imu_angular_velocity")
    ):
        raise ValueError("IMU profile is incompatible with this model")
    output.mkdir(parents=True, exist_ok=True)
    stream_specs = {}
    for s in cams:
        k = s["intrinsics"]
        w = max(1, round(k["width"] * profile["image_scale"]))
        h = max(1, round(k["height"] * profile["image_scale"]))
        sx, sy = w / k["width"], h / k["height"]
        stream_specs[s["id"]] = {
            "frame_id": s["frame_id"],
            "width": w,
            "height": h,
            "fx": k["fx"] * sx,
            "fy": k["fy"] * sy,
            "cx": k["cx"] * sx,
            "cy": k["cy"] * sy,
        }
    state_spec = mj.mjtState.mjSTATE_INTEGRATION
    size = mj.mj_stateSize(a, state_spec)

    def snapshot():
        x = np.empty(size)
        mj.mj_getState(a, d, x, state_spec)
        return x

    initial = snapshot()
    tasks = queue.Queue(maxsize=1)
    ready = threading.Event()
    stop = threading.Event()
    errors = []
    records = []
    camera_latest = {}
    drops = 0

    def camera_worker():
        renderers = {}
        try:
            private = mj.MjData(a)
            option = mj.MjvOption()
            option.geomgroup[:] = (
                [1, 1, 0, 0, 0, 1]
                if profile.get("visual_lod", False)
                else [1, 1, 1, 0, 0, 0]
            )
            rgen = np.random.default_rng(seed + 1)
            mj.mj_setState(a, private, initial, state_spec)
            mj.mj_forward(a, private)
            # Camera frames use the same integration snapshot, not the live writer.
            for s in cams:
                if stop.is_set():
                    return
                k = stream_specs[s["id"]]
                key = (k["height"], k["width"])
                if key not in renderers:
                    renderers[key] = mj.Renderer(a, height=key[0], width=key[1])
                r = renderers[key]
                r.disable_depth_rendering()
                r.update_scene(private, camera=s["frame_id"], scene_option=option)
                r.render()
            ready.set()
            while True:
                if stop.is_set():
                    break
                try:
                    item = tasks.get(timeout=0.1)
                except queue.Empty:
                    continue
                if item is None:
                    break
                tick, stamp, wall, x = item
                mj.mj_setState(a, private, x, state_spec)
                mj.mj_forward(a, private)
                valid = {}
                batch = {}
                for s in cams:
                    if stop.is_set():
                        return
                    k = stream_specs[s["id"]]
                    r = renderers[k["height"], k["width"]]
                    dep = "depth" in s["outputs"]
                    r.enable_depth_rendering() if dep else r.disable_depth_rendering()
                    r.update_scene(private, camera=s["frame_id"], scene_option=option)
                    im = r.render().copy()
                    if dep:
                        ok = (
                            np.isfinite(im)
                            & (im >= s["min_range_m"])
                            & (im <= s["max_range_m"])
                        )
                        im = im + rgen.normal(0, s["depth_noise_std_m"], im.shape)
                        ok &= (im >= s["min_range_m"]) & (im <= s["max_range_m"])
                        im = np.where(ok, im, np.nan).astype(np.float32)
                        valid[s["id"]] = int(ok.sum())
                    batch[s["id"]] = im
                camera_latest.clear()
                camera_latest.update(batch)
                records.append(
                    {
                        "tick": tick,
                        "simulation_time_s": stamp,
                        "wall_capture_s": wall,
                        "wall_delivery_s": time.perf_counter(),
                        "valid_depth_pixels": valid,
                    }
                )
        except BaseException as ex:
            errors.append(repr(ex))
            ready.set()
        finally:
            for r in renderers.values():
                try:
                    r.close()
                except BaseException as ex:
                    errors.append(repr(ex))

    worker = None
    if cams:
        worker = threading.Thread(
            target=camera_worker, name="mfr3duo-camera", daemon=True
        )
        worker.start()
        if not ready.wait(worker_timeout) or errors:
            stop.set()
            worker.join(timeout=worker_timeout)
            raise RuntimeError(f"camera warmup failed or timed out: {errors}")
    angles = np.linspace(-math.radians(275) / 2, math.radians(275) / 2, 1651)
    local = np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(angles))])
    groups = np.array([1, 1, 0, 0, 0, 0], np.uint8)
    state_latest = {}
    scan_latest = {}
    imu_latest = {}
    stamps = {"state": [], "lidar": [], "imu": []}
    lag = []
    wall0 = time.perf_counter()
    sim0 = float(d.time)
    start = d.body("base_link").xpos.copy()
    try:
        for tick in range(round(seconds * 1000) + 1):
            deadline = wall0 + tick * 0.001
            if not unpaced:
                pause = deadline - time.perf_counter()
                if pause > 0:
                    time.sleep(pause)
            if errors:
                raise RuntimeError(f"camera worker failed: {errors}")
            if tick:
                robot.step(command(robot, tick) if command else (0.0, 0.0, 0.0))
            ds, di, dl, dc = [
                due(tick, profile[k])
                for k in ("state_hz", "imu_hz", "lidar_hz", "camera_hz")
            ]
            if ds or di or dl or dc:
                mj.mj_forward(a, d)
            stamp = float(d.time)

            def log(k, tick=tick, stamp=stamp):
                stamps[k].append([tick, stamp, time.perf_counter() - wall0])

            if ds:
                state_latest = robot.state()
                assert all(np.isfinite(x).all() for x in state_latest.values())
                log("state")
            if (
                di
                and mj.mj_name2id(a, mj.mjtObj.mjOBJ_SENSOR, "imu_specific_force") >= 0
            ):
                imu_latest = {
                    "imu_specific_force": d.sensor("imu_specific_force").data.copy()
                    + rng.normal(0, imu["accel_noise_std_m_s2"], 3),
                    "imu_angular_velocity": d.sensor("imu_angular_velocity").data.copy()
                    + rng.normal(0, imu["gyro_noise_std_rad_s"], 3),
                }
                log("imu")
            if dl and lidars:
                for s in lidars:
                    site = d.site(s["frame_id"] + "_measurement")
                    dirs = (local @ site.xmat.reshape(3, 3).T).ravel()
                    dist = np.empty(len(local))
                    ids = np.empty(len(local), np.int32)
                    mj.mj_multiRay(
                        a,
                        d,
                        site.xpos,
                        dirs,
                        groups,
                        True,
                        -1,
                        ids,
                        dist,
                        None,
                        len(local),
                        s["max_range_m"],
                    )
                    ok = (dist >= s["min_range_m"]) & (dist <= s["max_range_m"])
                    noisy = dist + rng.normal(0, s["range_noise_std_m"], len(dist))
                    ok &= (noisy >= s["min_range_m"]) & (noisy <= s["max_range_m"])
                    rr = np.where(ok, noisy, np.nan)
                    scan_latest[s["id"]] = rr
                    scan_latest[s["id"] + "_pointcloud"] = local * rr[:, None]
                log("lidar")
            if dc and cams:
                item = (tick, stamp, time.perf_counter(), snapshot())
                try:
                    tasks.put_nowait(item)
                except queue.Full:
                    try:
                        tasks.get_nowait()
                        drops += 1
                    except queue.Empty:
                        pass
                    tasks.put_nowait(item)
            lag.append(max(0.0, time.perf_counter() - deadline))
        physics_wall = time.perf_counter() - wall0
    finally:
        if worker is not None:
            # Do not deadlock if render worker raised while queue was full.
            end = time.monotonic() + worker_timeout
            while worker.is_alive() and time.monotonic() < end:
                try:
                    tasks.put(None, timeout=min(0.1, max(0.0, end - time.monotonic())))
                    break
                except queue.Full:
                    continue
            worker.join(timeout=max(0.0, end - time.monotonic()))
            if worker.is_alive():
                stop.set()
                raise RuntimeError(
                    "camera shutdown timed out; terminate the consumer process before reuse"
                )
    if errors:
        raise RuntimeError(errors)
    for r in records:
        r["wall_capture_s"] -= wall0
        r["wall_delivery_s"] -= wall0
        r["latency_s"] = r["wall_delivery_s"] - r["wall_capture_s"]
    lat = [r["latency_s"] for r in records]
    delivery_wall = time.perf_counter() - wall0
    result = {
        "sim_time_s": float(d.time - sim0),
        "physics_wall_s": physics_wall,
        "rtf": float(d.time - sim0) / physics_wall,
        "counts": {
            **{k: len(v) for k, v in stamps.items()},
            "camera_batches": len(records),
        },
        "camera_streams": len(cams),
        "camera_drops": drops,
        "camera_latency_p50_s": float(np.median(lat)) if lat else None,
        "camera_latency_max_s": max(lat) if lat else None,
        "deadline_lag_p99_ms": float(np.percentile(lag, 99) * 1000),
        "deadline_lag_max_ms": max(lag) * 1000,
        "displacement_m": (d.body("base_link").xpos - start).tolist(),
        "warnings": sum(int(x.number) for x in d.warning),
        "camera_specs": stream_specs,
    }
    np.savez_compressed(
        output / "latest.npz",
        **state_latest,
        **scan_latest,
        **imu_latest,
        **camera_latest,
    )
    (output / "timestamps.json").write_text(
        json.dumps({**stamps, "camera": records}, indent=2)
    )
    result["physics_rtf"] = result["rtf"]
    result["delivery_wall_s"] = delivery_wall
    result["delivery_rtf"] = result["sim_time_s"] / delivery_wall
    result["output_wall_s"] = time.perf_counter() - wall0
    result["output_rtf"] = result["sim_time_s"] / result["output_wall_s"]
    result["latest_sample_stamps"] = {
        k: v[-1] if v else None for k, v in stamps.items()
    }
    result["latest_sample_stamps"]["camera"] = records[-1] if records else None
    result["observation_semantics"] = (
        "independently sampled latest values; not a synchronized observation"
    )
    (output / "result.json").write_text(json.dumps(result, indent=2))
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--profile",
        choices=["physics", "navigation", "manipulation", "learning", "full_sensor"],
        default="physics",
    )
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--variant", choices=["base", "vision_kit"], default="vision_kit")
    p.add_argument("--unpaced", action="store_true")
    p.add_argument("--model", type=Path)
    args = p.parse_args()
    if args.seconds <= 0:
        raise ValueError("positive seconds required")
    profile = json.loads((ROOT / "config/mjcf_profiles.json").read_text())["profiles"][
        args.profile
    ]
    sensors = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())
    a = mj.MjModel.from_xml_path(
        str(args.model or ROOT / "mjcf" / f"scene_{args.variant}.xml")
    )
    robot = Robot(a)
    robot.target[robot.spine] = 0.1
    for _ in range(1500):
        robot.step()

    def command(r, tick):
        r.target[r.arm[0]] = 0.08 * math.sin(2 * math.pi * tick / 4000)
        r.target[r.arm[7]] = -r.target[r.arm[0]]
        return (0.08 if tick < args.seconds * 800 else 0.0, 0.0, 0.0)

    print(
        json.dumps(
            run(
                robot,
                profile,
                sensors,
                args.seconds,
                args.output,
                unpaced=args.unpaced,
                command=command,
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
