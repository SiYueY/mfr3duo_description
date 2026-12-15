#!/usr/bin/env python3
"""Regression tests for the standalone description package."""

import argparse
import math
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
VARIANTS = {
    "base": (74, 73, 24, 0, 26, 29, 35),
    "vision_kit": (193, 192, 36, 10, 54, 61, 67),
}
PREFIX = "package://mfr3duo_description/"


def parsed(variant):
    return ET.parse(ROOT / "urdf" / f"mfr3duo_{variant}.urdf").getroot()


def semantic(element):
    return (
        element.tag,
        tuple(sorted(element.attrib.items())),
        (element.text or "").strip(),
        tuple(semantic(c) for c in element),
    )


class DescriptionTest(unittest.TestCase):
    def test_structure_and_geometry(self):
        used = set()
        for variant, expected in VARIANTS.items():
            with self.subTest(variant=variant):
                root = parsed(variant)
                links = root.findall("link")
                joints = root.findall("joint")
                names = {e.attrib["name"] for e in links}
                jnames = {e.attrib["name"] for e in joints}
                self.assertEqual(len(names), len(links))
                self.assertEqual(len(jnames), len(joints))
                parents = {
                    e.find("child").attrib["link"]: e.find("parent").attrib["link"]
                    for e in joints
                }
                self.assertEqual(len(parents), len(joints))
                self.assertEqual(names - parents.keys(), {"base_link"})
                for child, parent in parents.items():
                    self.assertIn(child, names)
                    self.assertIn(parent, names)
                    seen = {child}
                    while parent in parents:
                        self.assertNotIn(parent, seen)
                        seen.add(parent)
                        parent = parents[parent]
                    self.assertEqual(parent, "base_link")
                uris = {e.attrib["filename"] for e in root.iter("mesh")}
                self.assertEqual(
                    (
                        len(links),
                        len(joints),
                        sum(e.get("type") != "fixed" for e in joints),
                        len(root.findall("joint/mimic")),
                        len(uris),
                        len(root.findall("link/collision")),
                        len(root.findall("link/inertial")),
                    ),
                    expected,
                )
                for uri in uris:
                    self.assertTrue(uri.startswith(PREFIX), uri)
                    path = ROOT / uri[len(PREFIX) :]
                    self.assertTrue(path.is_file(), str(path))
                    self.assertTrue(path.resolve().is_relative_to(ROOT.resolve()))
                    used.add(path.resolve())
                for j in joints:
                    mimic = j.find("mimic")
                    if mimic is not None:
                        self.assertIn(mimic.attrib["joint"], jnames)
                        self.assertNotEqual(mimic.attrib["joint"], j.get("name"))
                    if j.get("type") in ("revolute", "prismatic"):
                        lim = j.find("limit")
                        self.assertIsNotNone(lim)
                        self.assertLessEqual(
                            float(lim.get("lower")), float(lim.get("upper"))
                        )
                for m in root.findall("link/inertial/mass"):
                    self.assertTrue(math.isfinite(float(m.get("value"))))
                    self.assertGreater(float(m.get("value")), 0)
                self.assertFalse(root.findall(".//ros2_control"))
                self.assertFalse(root.findall(".//gazebo"))
                self.assertFalse(any(n.endswith("_sc") for n in names))
        self.assertEqual(
            used,
            {
                p.resolve()
                for p in (ROOT / "meshes").rglob("*")
                if p.is_file() and p.suffix in (".dae", ".stl")
            },
        )
        self.assertEqual(len(used), 54)

    def test_sensor_profile(self):
        profile = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())
        self.assertEqual(profile["configuration"], "vision_kit")
        self.assertEqual(profile["calibration"], "synthetic_simulation")
        self.assertEqual(len(profile["devices"]), 10)
        self.assertEqual(len({d["id"] for d in profile["devices"]}), 10)
        frames = {x.get("name") for x in parsed("vision_kit").findall("link")}
        streams = [s for d in profile["devices"] for s in d["streams"]]
        self.assertEqual(len(streams), 18)
        self.assertEqual(len({s["id"] for s in streams}), 18)
        self.assertEqual(
            Counter(o for s in streams for o in s["outputs"]),
            {
                "rgb": 8,
                "depth": 7,
                "range_scan": 2,
                "point_cloud": 2,
                "linear_acceleration": 1,
                "angular_velocity": 1,
            },
        )
        for s in streams:
            self.assertIn(s["frame_id"], frames)
            if "intrinsics" in s:
                k = s["intrinsics"]
                self.assertGreater(k["fx"], 0)
                self.assertGreater(k["fy"], 0)
                self.assertLessEqual(k["cx"], k["width"])
                self.assertLessEqual(k["cy"], k["height"])
            if "min_range_m" in s:
                self.assertLess(s["min_range_m"], s["max_range_m"])

    def test_xacro_from_isolated_package(self):
        # No upstream description packages in the resource index.
        with tempfile.TemporaryDirectory(prefix="mfr3duo-test-") as tmp:
            prefix = Path(tmp)
            index = prefix / "share/ament_index/resource_index/packages"
            index.mkdir(parents=True)
            (index / "mfr3duo_description").touch()
            (prefix / "share/mfr3duo_description").symlink_to(ROOT.resolve())
            env = os.environ.copy()
            env["AMENT_PREFIX_PATH"] = tmp
            for key in ("ROS_PACKAGE_PATH", "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH"):
                env.pop(key, None)
            cmd = ["xacro", str(ROOT / "urdf/mfr3duo.urdf.xacro")]
            for v in VARIANTS:
                with self.subTest(variant=v):
                    run = subprocess.run(
                        cmd + [f"configuration:={v}"],
                        env=env,
                        text=True,
                        capture_output=True,
                        check=True,
                    )
                    self.assertEqual(
                        semantic(ET.fromstring(run.stdout)), semantic(parsed(v))
                    )
                    deps = subprocess.run(
                        cmd + ["--deps", f"configuration:={v}"],
                        env=env,
                        text=True,
                        capture_output=True,
                        check=True,
                    )
                    for f in deps.stdout.split():
                        self.assertTrue(
                            Path(f).resolve().is_relative_to(ROOT.resolve()), f
                        )
            default = subprocess.run(
                cmd, env=env, text=True, capture_output=True, check=True
            )
            self.assertEqual(
                semantic(ET.fromstring(default.stdout)), semantic(parsed("vision_kit"))
            )
            for invalid_configuration in ("invalid", "franka_hand"):
                invalid = subprocess.run(
                    cmd + [f"configuration:={invalid_configuration}"],
                    env=env,
                    capture_output=True,
                )
                self.assertNotEqual(invalid.returncode, 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--package-root", type=Path, default=ROOT)
    args, remaining = parser.parse_known_args()
    ROOT = args.package_root.resolve()
    unittest.main(argv=[sys.argv[0], *remaining], verbosity=2)
