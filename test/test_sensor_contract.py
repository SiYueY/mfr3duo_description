#!/usr/bin/env python3
"""Actual known-target positive measurements and invalid configuration rejection."""

import argparse
import copy
import json
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from support.mjcf_fixture import Robot, run
from support.sensor_contract import (
    lidar_directions,
    valid_measurements,
    validate_streams,
)

if not __debug__:
    raise RuntimeError("qualification needs Python assertions enabled")

p = argparse.ArgumentParser()
p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
root = p.parse_args().package_root.resolve()
cfg = yaml.safe_load((root / "config/sensors_sv.yaml").read_text())
path = root / "mjcf/scene_vision_kit.xml"
a = mj.MjModel.from_xml_path(str(path))
r = Robot(a)
for device, field, value in [
    (0, "min_range_m", 12),
    (0, "depth_noise_std_m", -1),
    (0, "max_range_m", float("nan")),
]:
    bad = copy.deepcopy(cfg)
    bad["devices"][device]["streams"][2][field] = value
    try:
        validate_streams(a, bad)
    except ValueError:
        pass
    else:
        raise AssertionError(field)
for field, value in [("fy", 123.0), ("cx", 20.0)]:
    bad = copy.deepcopy(cfg)
    bad["devices"][0]["streams"][0]["intrinsics"][field] = value
    try:
        validate_streams(a, bad)
    except ValueError:
        pass
    else:
        raise AssertionError(field)
bad = copy.deepcopy(cfg)
next(d for d in bad["devices"] if d["type"] == "lidar")["streams"][0][
    "horizontal_fov_deg"
] = 90
try:
    validate_streams(a, bad)
except ValueError:
    pass
else:
    raise AssertionError("LiDAR sector mutation")
for kind, field, value in [
    ("camera", "frame_id", "missing"),
    ("lidar", "frame_id", "lidar_rear"),
    ("imu", "frame_id", "lidar_front"),
    ("imu", "gyro_noise_std_rad_s", True),
    ("lidar", "range_noise_std_m", float("inf")),
]:
    bad = copy.deepcopy(cfg)
    next(d for d in bad["devices"] if d["type"] == kind)["streams"][0][field] = value
    try:
        validate_streams(a, bad)
    except ValueError:
        pass
    else:
        raise AssertionError((kind, field))

# Known static geometry in the actual native scene (not a synthetic sensor output).
spec = mj.MjSpec.from_file(str(path))
depth = cfg["devices"][0]["streams"][2]
depth["depth_noise_std_m"] = 0.0
camera = r.data.cam(depth["frame_id"])
rot = camera.xmat.reshape(3, 3)
centre = camera.xpos - rot[:, 2] * 1.5
spec.worldbody.add_geom(
    name="rmq_depth_target",
    type=mj.mjtGeom.mjGEOM_SPHERE,
    pos=centre,
    size=[0.2, 0, 0],
    group=0,
    contype=0,
    conaffinity=0,
    rgba=[1, 0, 0, 1],
)
lidars = [d["streams"][0] for d in cfg["devices"] if d["type"] == "lidar"]
for stream in lidars:
    stream["range_noise_std_m"] = 0.0
    site = r.data.site(stream["frame_id"] + "_measurement")
    centre = site.xpos + site.xmat.reshape(3, 3)[:, 0] * 2.0
    spec.worldbody.add_geom(
        name="rmq_" + stream["id"],
        type=mj.mjtGeom.mjGEOM_SPHERE,
        pos=centre,
        size=[0.2, 0, 0],
        group=0,
        contype=0,
        conaffinity=0,
        rgba=[1, 1, 1, 1],
    )
robot = Robot(spec.compile())
profile = json.loads((root / "config/mjcf_profiles.json").read_text())["profiles"][
    "full_sensor"
]
profile.update(camera_devices=["head_camera"], image_scale=1.0, camera_hz=1)
with tempfile.TemporaryDirectory() as tmp:
    result = run(robot, profile, cfg, 0.001, tmp, unpaced=True)
    assert result["warnings"] == 0 and result["counts"]["camera_batches"] == 1
    with np.load(Path(tmp) / "latest.npz") as data:
        im = data[depth["id"]]
        assert im.shape == (480, 640)
        assert abs(float(im[240, 320]) - 1.3) < 0.03, float(im[240, 320])
        for stream in lidars:
            scan = data[stream["id"]]
            pc = data[stream["id"] + "_pointcloud"]
            assert abs(scan[825] - 1.8) < 0.01, (stream["id"], scan[825])
            np.testing.assert_allclose(pc[825], [scan[825], 0, 0], atol=1e-10)
            # The two rays five degrees off axis also hit the sphere.
            theta = np.deg2rad(5)
            distance = 2 * np.cos(theta) - np.sqrt(0.2**2 - (2 * np.sin(theta)) ** 2)
            for sign in (-1, 1):
                index = 825 + sign * 30
                np.testing.assert_allclose(
                    pc[index],
                    distance * np.array([np.cos(theta), sign * np.sin(theta), 0]),
                    atol=1e-6,
                )
            ok = np.isfinite(scan)
            assert np.isnan(pc[~ok]).all()
            assert ok.any() and (~ok).any()
            np.testing.assert_allclose(
                pc[ok], lidar_directions(stream)[ok] * scan[ok, None], atol=1e-10
            )
angles = np.deg2rad([-137.5, 137.5])
np.testing.assert_allclose(
    lidar_directions(lidars[0])[[0, -1]],
    np.column_stack([np.cos(angles), np.sin(angles), np.zeros(2)]),
    atol=1e-12,
)
rng = np.random.default_rng(4)
for stream, key in [(depth, "depth_noise_std_m"), (lidars[0], "range_noise_std_m")]:
    lo, hi = stream["min_range_m"], stream["max_range_m"]
    values = np.array([np.nextafter(lo, 0), lo, hi, np.nextafter(hi, np.inf)])
    np.testing.assert_equal(
        valid_measurements(values, stream, key, rng), [np.nan, lo, hi, np.nan]
    )

assert np.isnan(
    valid_measurements(
        np.array([-1.0, np.inf, np.nan, 0.01, 100]), lidars[0], "range_noise_std_m", rng
    )
).all()
print(
    "PASS: actual target depth 1.3 m, both LiDAR +X targets 1.8 m, no-return NaN, eleven invalid contracts rejected"
)
