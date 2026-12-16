#!/usr/bin/env python3
"""Verify frozen authority bytes and every declared compiled field, without patching models."""

import argparse
import csv
import gzip
import hashlib
import io
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from support.sensor_contract import LIDAR_FOV_DEG, LIDAR_RAY_COUNT, validate_streams

p = argparse.ArgumentParser()
p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
root = p.parse_args().package_root.resolve()
q = root / "config/qualification"
freeze_bytes = (q / "SV07_FINAL_FREEZE.json").read_bytes()
assert (
    hashlib.sha256(freeze_bytes).hexdigest()
    == (q / "SV07_FINAL_FREEZE.sha256").read_text().split()[0]
)
freeze = json.loads(freeze_bytes)
raw = gzip.decompress((q / "PARAMETER_AUTHORITY.csv.gz").read_bytes())
assert hashlib.sha256(raw).hexdigest() == freeze["authority_sha256"]
rows = list(csv.DictReader(io.StringIO(raw.decode())))
assert (
    len(rows)
    == len({r["Parameter"] for r in rows})
    == freeze["frozen_parameter_records"]
)
assert all(
    r["Source"]
    and r["SourceClass"]
    and r["Reference"]
    and r["Qualification"]
    and r["Limitation"]
    for r in rows
)
assert mj.__version__ == "3.17.0"
for path, field in [
    (q / "PARAMETER_INDEX.json", "index_sha256"),
    (q / "OPERATING_RATE_DECISION.json", "operating_rate_decision_sha256"),
    (root / "config/sensors_sv.yaml", "sensor_config_sha256"),
]:
    assert hashlib.sha256(path.read_bytes()).hexdigest() == freeze[field], path
models = {
    v: mj.MjModel.from_xml_path(str(root / f"mjcf/mfr3duo_{v}.xml"))
    for v in ("base", "vision_kit")
}
objects = {
    k: getattr(mj.mjtObj, "mjOBJ_" + v)
    for k, v in {
        "body": "BODY",
        "jnt": "JOINT",
        "geom": "GEOM",
        "actuator": "ACTUATOR",
        "cam": "CAMERA",
        "sensor": "SENSOR",
        "eq": "EQUALITY",
        "site": "SITE",
    }.items()
}


def compiled(parameter):
    variant, *parts = parameter.split(".")
    a = models[variant]
    if parts == ["total_mass"]:
        return a.body_mass.sum()
    if parts[0] == "opt":
        return getattr(a.opt, parts[1])
    kind, name, field = parts
    idx = int(name) if name.isdigit() else mj.mj_name2id(a, objects[kind], name)
    assert idx >= 0, parameter
    return getattr(a, kind + "_" + field)[idx]


def flat(x, p=""):
    if isinstance(x, dict):
        for k, v in x.items():
            yield from flat(v, p + "." + k if p else k)
    elif isinstance(x, list) and any(isinstance(i, dict) for i in x):
        for i, v in enumerate(x):
            yield from flat(v, f"{p}[{i}]")
    else:
        yield p, x


selected = yaml.safe_load((root / "config/sensors_sv.yaml").read_text())
sfields = dict(flat(selected))
count = 0
sensor_count = 0
legacy_fields = {}
for name in ("physical_model.yaml", "reference_state.yaml", "mjcf_profiles.json"):
    legacy_fields.update(
        {
            name + "." + k: v
            for k, v in flat(yaml.safe_load((root / "config" / name).read_text()))
        }
    )
reference_count = 0
for row in rows:
    scope = row["Scope"]
    if scope == "COMPILED_SELECTED_MODEL":
        expected = json.loads(row["Value"])
        actual = compiled(row["Parameter"])
        np.testing.assert_allclose(
            actual, expected, rtol=1e-12, atol=1e-13, err_msg=row["Parameter"]
        )
        count += 1
    elif scope == "SV_EFFECTIVE_SENSOR_CONFIG":
        assert sfields[row["Parameter"].removeprefix("sensors.yaml.")] == json.loads(
            row["Value"]
        ), row["Parameter"]
        sensor_count += 1
    elif scope in ("REFERENCE_KEYFRAME", "REFERENCE_METADATA", "LEGACY_PROFILE"):
        assert legacy_fields[row["Parameter"]] == json.loads(row["Value"]), row[
            "Parameter"
        ]
        reference_count += 1
assert reference_count == 132
assert count == 14201 and sensor_count == 230
changes = json.loads((q / "PARAMETER_CHANGES.json").read_text())
assert len(changes) == len({r["parameter"] for r in changes}) == 198
expected_deltas = {
    r["Parameter"]
    for r in rows
    if r["Scope"] in ("COMPILED_SELECTED_MODEL", "SV_EFFECTIVE_SENSOR_CONFIG")
    and json.loads(r["Value"]) != json.loads(r["BaselineValue"])
}
assert {c["parameter"] for c in changes} == expected_deltas
for change in changes:
    name = change["parameter"]
    if name.startswith("sensors.yaml."):
        assert sfields[name.removeprefix("sensors.yaml.")] == change["effective"], name
    else:
        np.testing.assert_allclose(
            compiled(name), change["effective"], rtol=1e-12, atol=1e-13, err_msg=name
        )
physical = yaml.safe_load((root / "config/physical_model.yaml").read_text())
legacy = json.loads((root / "config/mjcf_profiles.json").read_text())
assert legacy["policy"]["lidar_ray_count"] == LIDAR_RAY_COUNT
by_name = {r["Parameter"]: r["Value"] for r in rows}
assert (
    int(by_name["lidar.rays"]) == LIDAR_RAY_COUNT
    and float(by_name["lidar.fov"]) == LIDAR_FOV_DEG
)
native = yaml.safe_load((root / "config/sensors.yaml").read_text())
for native_dev, selected_dev in zip(
    native["devices"], selected["devices"], strict=True
):
    assert native_dev["id"] == selected_dev["id"]
    for n, s in zip(native_dev["streams"], selected_dev["streams"], strict=True):
        assert {k: v for k, v in n.items() if k != "intrinsics"} == {
            k: v for k, v in s.items() if k != "intrinsics"
        }, n["id"]
        if "intrinsics" in n:
            nk, sk = n["intrinsics"], s["intrinsics"]
            assert (sk["width"], sk["height"]) == (640, 480)
            assert abs(nk["fy"] / nk["height"] - sk["fy"] / sk["height"]) < 1e-12
for v, a in models.items():
    assert (
        abs(a.body_mass.sum() - physical["mass_accounting"]["configurations_kg"][v])
        < 1e-9
    )
    i = a.actuator("franka_spine_vertical_joint_motor").id
    cap = physical["spine"]["nominal_motion_probe"]["total_force_limit_N"]
    np.testing.assert_equal(a.actuator_ctrlrange[i], [-cap, cap])
    d = mj.MjData(a)
    mj.mj_resetDataKeyframe(a, d, a.key("reference").id)
    mj.mj_forward(a, d)
    for j in range(a.njnt):
        if a.jnt_limited[j]:
            lo, hi = a.jnt_range[j]
            assert lo - 1e-12 <= d.qpos[a.jnt_qposadr[j]] <= hi + 1e-12, a.joint(j).name
    for i in range(a.nu):
        j = a.actuator_trnid[i, 0]
        n = a.joint(j).name
        if "fr3v2_1_joint" in n:
            expected = (
                d.qpos[a.jnt_qposadr[j]]
                + d.qfrc_bias[a.jnt_dofadr[j]] / a.actuator_gainprm[i, 0]
            )
            assert abs(d.ctrl[i] - expected) < 1e-12, n
        elif n == "franka_spine_vertical_joint":
            assert abs(d.ctrl[i] - d.qfrc_bias[a.jnt_dofadr[j]]) < 1e-9
    validate_streams(a, selected)
    validate_streams(a, native)
print(
    f"PASS: {len(rows)} provenance records, {count} compiled fields, {sensor_count} effective sensor fields, {len(changes)} frozen changes; reference controls and both sensor rasters"
)
