"""Linux OSMesa full-observation throughput gate. Run from source root."""

import hashlib
import json
import math
import os
import resource
import time
import traceback
from multiprocessing import get_context, shared_memory
from pathlib import Path

import mujoco as m
import numpy as np
import yaml
from support.rmq_controller import FeedbackRobot as Robot
from support.sensor_contract import validate_streams


def worker(conn, shm_name, streams, shape, total):
    shm = None
    try:
        shm = shared_memory.SharedMemory(name=shm_name)
        a = m.MjModel.from_xml_path("mjcf/scene_vision_kit.xml")
        d = m.MjData(a)
        opt = m.MjvOption()
        opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
        with m.Renderer(a, height=480, width=640) as ren:
            while True:
                q = conn.recv()
                if q is None:
                    break
                d.qpos[:] = q
                m.mj_forward(a, d)
                for n, frame, dep, off, size in streams:
                    ren.enable_depth_rendering() if dep else ren.disable_depth_rendering()
                    ren.update_scene(d, camera=frame, scene_option=opt)
                    arr = ren.render()
                    view = np.ndarray(
                        arr.shape, dtype=arr.dtype, buffer=shm.buf, offset=off
                    )
                    view[:] = arr
                    del view
                conn.send(("ok", os.getpid()))
    except BaseException as ex:
        conn.send(("error", repr(ex), traceback.format_exc()))
    finally:
        if shm is not None:
            shm.close()
        conn.close()


def main():
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    e = parser.parse_args().output
    e.mkdir(parents=True, exist_ok=True)
    if not __debug__ or os.environ.get("MUJOCO_GL") != "osmesa":
        raise RuntimeError("use ordinary Python and MUJOCO_GL=osmesa")
    rate, seconds, workers = 0.5, 300, 3
    cfg = yaml.safe_load(Path("config/sensors_sv.yaml").read_text())
    r = Robot(m.MjModel.from_xml_path("mjcf/scene_vision_kit.xml"))
    a, d = r.model, r.data
    r.target[r.spine] = 0.1
    for _ in range(1500):
        r.step()
    validate_streams(a, cfg)
    streams = []
    spec = {}
    lidars = []
    offset = 0
    for dev in cfg["devices"]:
        for s in dev["streams"]:
            if dev["type"] == "camera":
                dep = "depth" in s["outputs"]
                size = 480 * 640 * (4 if dep else 3)
                streams.append((s["id"], s["frame_id"], dep, offset, size))
                spec[s["id"]] = s
                offset += size
            elif dev["type"] == "lidar":
                lidars.append(s)
            elif dev["type"] == "imu":
                imu = s
    ctx = get_context("spawn")
    shm = shared_memory.SharedMemory(create=True, size=offset)
    ps = []
    cs = []
    rng = np.random.default_rng(37)
    records = []
    resources = []
    counts = dict(state=0, imu=0, lidar=0, camera=0)
    times = {}
    payloads = {}

    def capture():
        for c in cs:
            c.send(d.qpos.copy())
        for c in cs:
            if not c.poll(20):
                raise TimeoutError("worker timed out")
            v = c.recv()
            if v[0] != "ok":
                raise RuntimeError(v)
        batch = {}
        for n, _, dep, off, size in streams:
            im = np.ndarray(
                (480, 640) if dep else (480, 640, 3),
                dtype=np.float32 if dep else np.uint8,
                buffer=shm.buf,
                offset=off,
            ).copy()
            if dep:
                s = spec[n]
                ok = (
                    np.isfinite(im)
                    & (im >= s["min_range_m"])
                    & (im <= s["max_range_m"])
                )
                im = im + rng.normal(0, s["depth_noise_std_m"], im.shape)
                ok &= (im >= s["min_range_m"]) & (im <= s["max_range_m"])
                im = np.where(ok, im, np.nan).astype(np.float32)
            batch[n] = im
        return batch

    try:
        for k in range(workers):
            parent, child = ctx.Pipe()
            p = ctx.Process(
                target=worker,
                args=(child, shm.name, streams[k::workers], (480, 640), offset),
            )
            p.start()
            child.close()
            ps.append(p)
            cs.append(parent)
        capture()
        wall0 = time.perf_counter()
        sim0 = d.time
        last_sample = -1.0

        def sample():
            rows = []
            for pid in [os.getpid(), *[p.pid for p in ps]]:
                rss = 0
                pss = 0
                for line in Path(f"/proc/{pid}/smaps_rollup").read_text().splitlines():
                    if line.startswith("Rss:"):
                        rss = int(line.split()[1])
                    if line.startswith("Pss:"):
                        pss = int(line.split()[1])
                st = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
                rows.append(
                    dict(
                        pid=pid,
                        rss_kib=rss,
                        pss_kib=pss,
                        cpu_s=(int(st[11]) + int(st[12])) / os.sysconf("SC_CLK_TCK"),
                    )
                )
            resources.append(
                dict(
                    wall=time.perf_counter() - wall0,
                    sim=float(d.time - sim0),
                    processes=rows,
                )
            )

        sample()
        qarm = r.target[r.arm].copy()
        for tick in range(round(seconds * 1000) + 1):
            if tick:
                r.target[r.spine] = 0.1 + 0.025 * math.sin(tick * 0.001 * 2 * math.pi)
                r.target[r.arm] = qarm + np.array(
                    [0.06, 0.04, 0.04, 0.04, 0.03, 0.03, 0.03] * 2
                ) * math.sin(tick * 0.001 * math.pi / 2)
                r.target[r.grip] = 0.1 + 0.06 * math.sin(tick * 0.001 * math.pi / 2)
                r.step(
                    (
                        0.05 * math.sin(tick * 0.001 * math.pi / 4),
                        0.025 * math.sin(tick * 0.001 * math.pi / 3),
                        0.05 * math.sin(tick * 0.001 * math.pi / 5),
                    )
                )
            due = lambda hz: tick == 0 or tick * hz // 1000 > (tick - 1) * hz // 1000
            if any(due(hz) for hz in (500, 100, 30, rate)):
                m.mj_forward(a, d)
            if due(500):
                payloads["state"] = r.state()
                times["state"] = tick
                counts["state"] += 1
            if due(100):
                payloads["imu"] = {
                    "imu_specific_force": d.sensor("imu_specific_force").data.copy()
                    + rng.normal(0, imu["accel_noise_std_m_s2"], 3),
                    "imu_angular_velocity": d.sensor("imu_angular_velocity").data.copy()
                    + rng.normal(0, imu["gyro_noise_std_rad_s"], 3),
                }
                times["imu"] = tick
                counts["imu"] += 1
            if due(30):
                z = {}
                for s in lidars:
                    site = d.site(s["frame_id"] + "_measurement")
                    angles = np.linspace(
                        -math.radians(s["horizontal_fov_deg"]) / 2,
                        math.radians(s["horizontal_fov_deg"]) / 2,
                        1651,
                    )
                    local = np.c_[np.cos(angles), np.sin(angles), np.zeros(len(angles))]
                    dist = np.empty(len(local))
                    ids = np.empty(len(local), np.int32)
                    m.mj_multiRay(
                        a,
                        d,
                        site.xpos,
                        (local @ site.xmat.reshape(3, 3).T).ravel(),
                        np.array([1, 1, 0, 0, 0, 0], np.uint8),
                        True,
                        -1,
                        ids,
                        dist,
                        None,
                        len(local),
                        s["max_range_m"],
                    )
                    ok = (dist >= s["min_range_m"]) & (dist <= s["max_range_m"])
                    rr = dist + rng.normal(0, s["range_noise_std_m"], len(local))
                    rr = np.where(
                        ok & (rr >= s["min_range_m"]) & (rr <= s["max_range_m"]),
                        rr,
                        np.nan,
                    )
                    z[s["id"]] = rr
                    z[s["id"] + "_pointcloud"] = local * rr[:, None]
                payloads["lidar"] = z
                times["lidar"] = tick
                counts["lidar"] += 1
            if due(rate):
                t = time.perf_counter()
                bound = {k: v.copy() for v in payloads.values() for k, v in v.items()}
                batch = capture()
                obs = {**bound, **batch}
                assert len(obs) == 138 and all(x <= tick for x in times.values())
                counts["camera"] += 1
                assert all(
                    np.isfinite(batch[n]).any()
                    for n, _, depth, _, _ in streams
                    if depth
                )
                hashes = {
                    k: hashlib.sha256(v.tobytes()).hexdigest() for k, v in obs.items()
                }
                records.append(
                    dict(
                        tick=tick,
                        source_ticks=times.copy(),
                        latency=time.perf_counter() - t,
                        hashes=hashes,
                    )
                )
                if time.perf_counter() - wall0 - last_sample >= 2:
                    sample()
                    last_sample = time.perf_counter() - wall0
        sample()
        wall = time.perf_counter() - wall0
        (
            e / f"resources-confirm-{os.environ['MUJOCO_GL']}-{rate}-{workers}.json"
        ).write_text(json.dumps(resources, indent=2))
        totals = [sum(v["pss_kib"] for v in x["processes"]) for x in resources]
        cpus = [sum(v["cpu_s"] for v in x["processes"]) for x in resources]
        print(
            json.dumps(
                dict(
                    backend=os.environ["MUJOCO_GL"],
                    workers=workers,
                    rate=rate,
                    resource_samples=len(resources),
                    pss_initial_kib=totals[0],
                    pss_peak_kib=max(totals),
                    pss_final_kib=totals[-1],
                    mean_total_cpu_cores=(cpus[-1] - cpus[0]) / wall,
                    pss_after_10s_kib=[
                        sum(v["pss_kib"] for v in x["processes"])
                        for x in resources
                        if x["wall"] > 10
                    ],
                )
            ),
            flush=True,
        )
        (
            e
            / f"integrated-confirm-{os.environ['MUJOCO_GL']}-{rate}-{workers}-manifest.json"
        ).write_text(json.dumps(records, indent=2))
        np.savez_compressed(
            e
            / f"integrated-confirm-{os.environ['MUJOCO_GL']}-{rate}-{workers}-final.npz",
            **obs,
        )
        print(
            json.dumps(
                dict(
                    backend=os.environ["MUJOCO_GL"],
                    workers=workers,
                    rate=rate,
                    sim_seconds=d.time - sim0,
                    wall=wall,
                    rtf=(d.time - sim0) / wall,
                    counts=counts,
                    latency_p50=float(np.median([v["latency"] for v in records])),
                    latency_p95=float(
                        np.percentile([v["latency"] for v in records], 95)
                    ),
                    age_ms={
                        k: max(v["tick"] - v["source_ticks"][k] for v in records)
                        for k in times
                    },
                    fields=len(obs),
                    warnings=sum(w.number for w in d.warning),
                    parent_peak_rss_kib=resource.getrusage(
                        resource.RUSAGE_SELF
                    ).ru_maxrss,
                    all_depth_positive=all(
                        np.isfinite(obs[s[0]]).any() for s in streams if s[2]
                    ),
                )
            ),
            flush=True,
        )
        assert counts == dict(state=150001, imu=30001, lidar=9001, camera=151)
        assert [r["tick"] for r in records] == list(range(0, 300001, 2000))
        assert not any(w.number for w in d.warning)
        assert (
            seconds / wall >= 1.1
            and np.percentile([v["latency"] for v in records], 95) <= 2
        )
    finally:
        for c in cs:
            try:
                c.send(None)
            except Exception:
                pass
        for p in ps:
            p.join(10)
            if p.is_alive():
                p.terminate()
                p.join()
        print(
            json.dumps(
                dict(
                    backend=os.environ["MUJOCO_GL"],
                    workers=workers,
                    rate=rate,
                    worker_exits=[p.exitcode for p in ps],
                )
            ),
            flush=True,
        )
        for c in cs:
            c.close()
        shm.close()
        shm.unlink()
    assert all(p.exitcode == 0 for p in ps)


if __name__ == "__main__":
    main()
