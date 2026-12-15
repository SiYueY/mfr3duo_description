#!/usr/bin/env python3
"""Real CPU-rendered data and timestamp checks, no mock sensor values."""

import argparse
import json
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

p = argparse.ArgumentParser()
p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
args, rest = p.parse_known_args()
ROOT = args.package_root.resolve()
sys.path.insert(0, str(ROOT / "examples"))
from mjcf_runtime import Robot, run  # noqa: E402 - import the selected installed example


class SensorTest(unittest.TestCase):
    def test_all_profiles(self):
        profiles = json.loads((ROOT / "config/mjcf_profiles.json").read_text())[
            "profiles"
        ]
        sensors = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())
        for mode, count in (
            ("physics", 0),
            ("navigation", 8),
            ("manipulation", 7),
            ("learning", 4),
            ("full_sensor", 15),
        ):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                r = Robot(
                    mj.MjModel.from_xml_path(str(ROOT / "mjcf/scene_vision_kit.xml"))
                )
                r.target[r.spine] = 0.1
                for _ in range(1500):
                    r.step()
                result = run(
                    r,
                    profiles[mode],
                    sensors,
                    0.1,
                    tmp,
                    command=lambda r, t: (0.08, 0.0, 0.0),
                )
                self.assertEqual(result["camera_streams"], count)
                self.assertEqual(result["warnings"], 0)
                self.assertAlmostEqual(result["sim_time_s"], 0.1)
                self.assertEqual(result["counts"]["state"], 11)
                with np.load(Path(tmp) / "latest.npz") as a:
                    for name, spec in result["camera_specs"].items():
                        im = a[name]
                        self.assertEqual(im.shape[:2], (spec["height"], spec["width"]))
                        if "depth" in name:
                            self.assertEqual(im.dtype, np.float32)
                            self.assertFalse(np.isinf(im).any())
                        else:
                            self.assertEqual(im.shape[2], 3)
                            self.assertEqual(im.dtype, np.uint8)
                    if profiles[mode]["lidar_hz"]:
                        for dev in sensors["devices"]:
                            if dev["type"] != "lidar":
                                continue
                            for s in dev["streams"]:
                                scan = a[s["id"]]
                                xyz = a[s["id"] + "_pointcloud"]
                                self.assertEqual(scan.shape, (1651,))
                                self.assertEqual(xyz.shape, (1651, 3))
                                ok = np.isfinite(scan)
                                np.testing.assert_allclose(
                                    np.linalg.norm(xyz[ok], axis=1), scan[ok], atol=1e-9
                                )
                    if profiles[mode]["imu_hz"]:
                        self.assertTrue(np.isfinite(a["imu_specific_force"]).all())
                stamps = json.loads((Path(tmp) / "timestamps.json").read_text())
                for k in ("state", "imu", "lidar"):
                    self.assertTrue(
                        all(b[1] > a[1] for a, b in zip(stamps[k], stamps[k][1:]))
                    )
                self.assertTrue(
                    all(
                        x["wall_delivery_s"] >= x["wall_capture_s"]
                        for x in stamps["camera"]
                    )
                )
                self.assertTrue(
                    all(
                        b["tick"] > a["tick"]
                        for a, b in zip(stamps["camera"], stamps["camera"][1:])
                    )
                )


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0], *rest], verbosity=2)
