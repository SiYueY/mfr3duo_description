#!/usr/bin/env python3
"""Reference consumer contracts and bounded camera lifecycle."""

import argparse
import copy
import json
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np
import yaml

parser = argparse.ArgumentParser()
parser.add_argument(
    "--package-root", type=Path, default=Path(__file__).resolve().parents[1]
)
args, rest = parser.parse_known_args()
ROOT = args.package_root.resolve()
from support.mjcf_runtime import Robot, run


class RuntimeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = json.loads((ROOT / "config/mjcf_profiles.json").read_text())[
            "profiles"
        ]
        cls.sensors = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())

    def robot(self, variant="vision_kit"):
        return Robot(
            mj.MjModel.from_xml_path(str(ROOT / "mjcf" / f"scene_{variant}.xml"))
        )

    def test_variant_profile_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            r = self.robot("base")
            with self.assertRaisesRegex(ValueError, "incompatible"):
                run(r, self.profiles["full_sensor"], self.sensors, 0.01, tmp)

    def test_invalid_timestep_and_duration(self):
        a = mj.MjModel.from_xml_path(str(ROOT / "mjcf/scene_base.xml"))
        a.opt.timestep = 0.002
        with self.assertRaisesRegex(ValueError, "1 ms"):
            Robot(a)
        r = self.robot("base")
        with tempfile.TemporaryDirectory() as tmp:
            for seconds in (float("nan"), float("inf"), 0, -1, 0.0005, 0.0015, 60.001):
                with self.assertRaises(ValueError):
                    run(r, self.profiles["physics"], self.sensors, seconds, tmp)

    def test_actuator_semantics_and_targets(self):
        r = self.robot("base")
        model = r.model
        i = r.arm[0]
        model.actuator_biastype[i] = mj.mjtBias.mjBIAS_NONE
        with self.assertRaisesRegex(ValueError, "actuator semantics"):
            Robot(model)
        r = self.robot("base")
        i = r.arm[0]
        r.model.actuator_gainprm[i, 0] = 100
        r.model.actuator_biasprm[i, 1] = -100
        r = Robot(r.model)
        self.assertEqual(r.arm_gains[0], 100)
        target = r.target.copy()
        for invalid in (float("nan"), float("inf"), 100.0):
            r.target[i] = invalid
            with self.assertRaises(ValueError):
                r.step()
        r.target[:] = target
        with self.assertRaisesRegex(ValueError, "base velocity"):
            r.step((0, float("nan"), 0))
        r.step()

    def test_telemetry(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = run(
                self.robot("base"),
                self.profiles["physics"],
                self.sensors,
                0.02,
                tmp,
                unpaced=True,
            )
            self.assertAlmostEqual(result["sim_time_s"], 0.02)
            self.assertEqual(result["counts"]["state"], 3)
            self.assertGreaterEqual(result["physics_rtf"], result["delivery_rtf"])
            self.assertGreaterEqual(result["delivery_rtf"], result["output_rtf"])
            self.assertEqual(result["latest_sample_stamps"]["state"][0], 20)
            self.assertIn("not a synchronized", result["observation_semantics"])

    def test_renderer_init_error(self):
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch(
                "support.mjcf_runtime.mj.Renderer",
                side_effect=RuntimeError("injected failure"),
            ),
        ):
            with self.assertRaisesRegex(RuntimeError, "injected failure"):
                run(
                    self.robot(),
                    self.profiles["learning"],
                    self.sensors,
                    0.01,
                    tmp,
                    worker_timeout=0.5,
                )
        self.assertFalse(any(t.name == "mfr3duo-camera" for t in threading.enumerate()))

    def test_renderer_init_timeout(self):
        entered = threading.Event()
        release = threading.Event()

        def blocked(*a, **kw):
            entered.set()
            release.wait(5)
            raise RuntimeError("released")

        with (
            tempfile.TemporaryDirectory() as tmp,
            patch("support.mjcf_runtime.mj.Renderer", side_effect=blocked),
        ):
            r = self.robot()
            start = time.monotonic()
            try:
                with self.assertRaisesRegex(RuntimeError, "timed out"):
                    run(
                        r,
                        self.profiles["learning"],
                        self.sensors,
                        0.01,
                        tmp,
                        worker_timeout=0.1,
                    )
                self.assertTrue(entered.is_set())
                self.assertLess(time.monotonic() - start, 1.5)
            finally:
                release.set()
                for t in threading.enumerate():
                    if t.name == "mfr3duo-camera":
                        t.join(timeout=2)

    def test_renderer_shutdown_timeout(self):
        entered = threading.Event()
        release = threading.Event()

        class BlockedRenderer:
            def __init__(self, *a, **kw):
                self.calls = 0

            def disable_depth_rendering(self):
                pass

            def enable_depth_rendering(self):
                pass

            def update_scene(self, *a, **kw):
                pass

            def close(self):
                pass

            def render(self):
                self.calls += 1
                if self.calls > 1:
                    entered.set()
                    release.wait(5)
                return np.zeros((120, 212, 3), dtype=np.uint8)

        # Select exactly one RGB stream, so the first render is warmup.
        sensors = copy.deepcopy(self.sensors)
        for dev in sensors["devices"]:
            if dev["id"] == "left_wrist":
                dev["streams"] = [s for s in dev["streams"] if "rgb" in s["outputs"]]
        profile = copy.deepcopy(self.profiles["learning"])
        profile["camera_devices"] = ["left_wrist"]
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch("support.mjcf_runtime.mj.Renderer", BlockedRenderer),
        ):
            try:
                with self.assertRaisesRegex(RuntimeError, "shutdown timed out"):
                    run(self.robot(), profile, sensors, 0.01, tmp, worker_timeout=0.2)
                self.assertTrue(entered.is_set())
            finally:
                release.set()
                for t in threading.enumerate():
                    if t.name == "mfr3duo-camera":
                        t.join(timeout=2)
        self.assertFalse(any(t.name == "mfr3duo-camera" for t in threading.enumerate()))


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0], *rest], verbosity=2)
