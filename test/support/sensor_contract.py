"""Validation and geometry of the finite native measurement consumer."""

import math

import mujoco as mj
import numpy as np

LIDAR_RAY_COUNT = 1651
LIDAR_FOV_DEG = 275.0


def _nonnegative(value, label):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError(f"invalid {label}: {value}")


def _range(stream, noise):
    lo, hi = stream["min_range_m"], stream["max_range_m"]
    _nonnegative(lo, "minimum range")
    _nonnegative(hi, "maximum range")
    _nonnegative(stream[noise], noise)
    if not 0 < lo < hi:
        raise ValueError("measurement range must be strictly ordered and positive")


def _measurement_site(model, frame):
    site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, frame + "_measurement")
    if (
        site < 0
        or model.body(model.site_bodyid[site]).name != frame
        or np.any(model.site_pos[site])
        or abs(model.site_quat[site, 0]) != 1
    ):
        raise ValueError(f"incompatible measurement site: {frame}")
    return site


def validate_streams(model, sensors):
    seen = set()
    for device in sensors["devices"]:
        for stream in device["streams"]:
            if stream["id"] in seen:
                raise ValueError("duplicate measurement stream")
            seen.add(stream["id"])
            kind = device["type"]
            if kind == "camera":
                k = stream["intrinsics"]
                if any(type(k[q]) is not int or k[q] <= 0 for q in ("width", "height")):
                    raise ValueError("invalid raster")
                for q in ("fx", "fy", "cx", "cy"):
                    _nonnegative(k[q], q)
                if (
                    k["fx"] <= 0
                    or k["fy"] <= 0
                    or not math.isclose(k["fx"], k["fy"], rel_tol=1e-9)
                    or not math.isclose(k["cx"], k["width"] / 2, abs_tol=1e-9)
                    or not math.isclose(k["cy"], k["height"] / 2, abs_tol=1e-9)
                ):
                    raise ValueError("unsupported non-centered pinhole projection")
                cam = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, stream["frame_id"])
                if (
                    cam < 0
                    or model.body(model.cam_bodyid[cam]).name != stream["frame_id"]
                    or np.any(model.cam_pos[cam])
                    or abs(model.cam_quat[cam, 1]) != 1
                ):
                    raise ValueError(f"incompatible optical frame: {stream['id']}")
                fovy = math.degrees(2 * math.atan(k["height"] / (2 * k["fy"])))
                if not math.isclose(model.cam_fovy[cam], fovy, abs_tol=1e-7):
                    raise ValueError(f"camera vertical FOV mismatch: {stream['id']}")
                if "depth" in stream["outputs"]:
                    _range(stream, "depth_noise_std_m")
            elif kind == "lidar":
                _measurement_site(model, stream["frame_id"])
                if stream["frame_id"] != device["id"]:
                    raise ValueError("incompatible LiDAR device and frame")
                _range(stream, "range_noise_std_m")
                if stream["horizontal_fov_deg"] != LIDAR_FOV_DEG:
                    raise ValueError("LiDAR sector differs from frozen model")
            elif kind == "imu":
                site = _measurement_site(model, stream["frame_id"])
                for name, expected in (
                    ("imu_specific_force", mj.mjtSensor.mjSENS_ACCELEROMETER),
                    ("imu_angular_velocity", mj.mjtSensor.mjSENS_GYRO),
                ):
                    i = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR, name)
                    if (
                        i < 0
                        or model.sensor_type[i] != expected
                        or model.sensor_objid[i] != site
                    ):
                        raise ValueError(f"incompatible IMU binding: {name}")
                for q in ("accel_noise_std_m_s2", "gyro_noise_std_rad_s"):
                    _nonnegative(stream[q], q)
            else:
                raise ValueError(f"unsupported sensor type: {kind}")


def lidar_directions(stream):
    half = math.radians(stream["horizontal_fov_deg"]) / 2
    angles = np.linspace(-half, half, LIDAR_RAY_COUNT)
    return np.column_stack([np.cos(angles), np.sin(angles), np.zeros(len(angles))])


def valid_measurements(raw, stream, noise_key, rng):
    lo, hi = stream["min_range_m"], stream["max_range_m"]
    ok = np.isfinite(raw) & (raw >= lo) & (raw <= hi)
    noisy = raw + rng.normal(0, stream[noise_key], raw.shape)
    ok &= np.isfinite(noisy) & (noisy >= lo) & (noisy <= hi)
    return np.where(ok, noisy, np.nan)
