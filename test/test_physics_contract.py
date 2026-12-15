#!/usr/bin/env python3
"""Model invariants independent of an external research snapshot."""

import argparse
import math
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
VARIANTS = ("base", "vision_kit", "franka_hand")


def read(variant):
    return ET.parse(ROOT / "urdf" / f"mfr3duo_{variant}.urdf").getroot()


def vec(value):
    return np.array([float(x) for x in value.split()])


def rotation(rpy):
    r, p, y = rpy
    a, b, c = np.cos(rpy)
    d, e, f = np.sin(rpy)
    return np.array(
        [
            [c * b, c * e * d - f * a, c * e * a + f * d],
            [f * b, f * e * d + c * a, f * e * a - c * d],
            [-e, b * d, b * a],
        ]
    )


def origin(element):
    o = element.find("origin")
    return (
        (np.zeros(3), np.eye(3))
        if o is None
        else (vec(o.get("xyz", "0 0 0")), rotation(vec(o.get("rpy", "0 0 0"))))
    )


def inertia(element):
    m = float(element.find("mass").get("value"))
    p, r = origin(element)
    a = {k: float(v) for k, v in element.find("inertia").attrib.items()}
    i = np.array(
        [
            [a["ixx"], a["ixy"], a["ixz"]],
            [a["ixy"], a["iyy"], a["iyz"]],
            [a["ixz"], a["iyz"], a["izz"]],
        ]
    )
    return m, p, r @ i @ r.T


class PhysicalContractTest(unittest.TestCase):
    def test_standard_fields(self):
        allowed = {
            "robot",
            "link",
            "joint",
            "visual",
            "collision",
            "origin",
            "geometry",
            "mesh",
            "box",
            "cylinder",
            "sphere",
            "material",
            "color",
            "texture",
            "inertial",
            "mass",
            "inertia",
            "parent",
            "child",
            "axis",
            "limit",
            "dynamics",
            "safety_controller",
            "mimic",
            "calibration",
        }
        for v in VARIANTS:
            root = read(v)
            self.assertFalse({e.tag for e in root.iter()} - allowed)
            for link in root.findall("link"):
                self.assertEqual(set(link.attrib), {"name"})
                self.assertTrue(
                    all(e.tag in ("visual", "collision", "inertial") for e in link)
                )
                for c in link.findall("collision"):
                    self.assertTrue(all(e.tag in ("origin", "geometry") for e in c))
            for d in root.iter("dynamics"):
                self.assertLessEqual(set(d.attrib), {"damping", "friction"})

    def test_inertial_and_wheels(self):
        for variant in VARIANTS:
            root = read(variant)
            links = {link.get("name"): link for link in root.findall("link")}
            for link in links.values():
                e = link.find("inertial")
                if e is None:
                    if link.find("collision") is not None:
                        self.assertEqual(link.get("name"), "base_link")
                    continue
                m, p, i = inertia(e)
                self.assertGreater(m, 0)
                self.assertTrue(np.isfinite(p).all() and np.isfinite(i).all())
                eig = np.linalg.eigvalsh(i)
                self.assertGreater(eig[0], 0)
                self.assertGreaterEqual(eig[0] + eig[1] - eig[2], -1e-10)
            for j in root.findall("joint"):
                if j.get("type") == "fixed":
                    continue
                n = j.find("child").get("link")
                self.assertIsNotNone(links[n].find("inertial"))
                a = vec(j.find("axis").get("xyz"))
                self.assertAlmostEqual(np.linalg.norm(a), 1, places=10)
                for k in ("effort", "velocity"):
                    self.assertGreater(float(j.find("limit").get(k)), 0)
                if n not in ("argo_drive_front_link", "argo_drive_rear_link"):
                    continue
                link = links[n]
                m, p, i = inertia(link.find("inertial"))
                c = link.find("collision")
                _, r = origin(c)
                cy = c.find("geometry/cylinder")
                radius, h = float(cy.get("radius")), float(cy.get("length"))
                expected = (
                    r
                    @ np.diag(
                        [m * (3 * radius**2 + h * h) / 12] * 2 + [m * radius**2 / 2]
                    )
                    @ r.T
                )
                np.testing.assert_allclose(i, expected, atol=1e-12, rtol=1e-9)
                self.assertAlmostEqual(float(a @ i @ a), m * radius**2 / 2, places=12)

    def test_attachment_inertia(self):
        root = read("vision_kit")
        links = {link.get("name"): link for link in root.findall("link")}
        for n in (
            "camera_front_link",
            "camera_rear_link",
            "camera_left_link",
            "camera_right_link",
            "left__wrist_camera_link",
            "right__wrist_camera_link",
        ):
            link = links[n]
            m, p, i = inertia(link.find("inertial"))
            self.assertAlmostEqual(m, 0.058 if "wrist" in n else 0.116)
            c = link.find("collision")
            center, r = origin(c)
            x, y, z = vec(c.find("geometry/box").get("size"))
            expected = (
                r
                @ np.diag(
                    [
                        m * (y * y + z * z) / 12,
                        m * (x * x + z * z) / 12,
                        m * (x * x + y * y) / 12,
                    ]
                )
                @ r.T
            )
            np.testing.assert_allclose(p, center, atol=1e-12)
            np.testing.assert_allclose(i, expected, atol=1e-12, rtol=1e-9)
        for n, mass in (
            ("imu_body_link", 0.062),
            ("lidar_front", 0.67),
            ("lidar_rear", 0.67),
            ("head_camera_center", 0.060),
        ):
            self.assertAlmostEqual(inertia(links[n].find("inertial"))[0], mass)
        for s in ("left", "right"):
            m, p, i = inertia(links[s + "_ur_to_robotiq_link"].find("inertial"))
            r, h = 0.0375, 0.0169
            np.testing.assert_allclose(
                i,
                np.diag([m * (3 * r * r + h * h) / 12] * 2 + [m * r * r / 2]),
                atol=1e-12,
            )
        self.assertAlmostEqual(
            sum(
                float(link.find("inertial/mass").get("value"))
                for link in links.values()
                if link.find("inertial/mass") is not None
            ),
            180.76203154608007,
        )

    def test_reference_and_mimic(self):
        states = yaml.safe_load((ROOT / "config/reference_state.yaml").read_text())[
            "reference_state"
        ]
        self.assertEqual(set(states), set(VARIANTS))
        for v in VARIANTS:
            q = states[v]
            js = {
                j.get("name"): j
                for j in read(v).findall("joint")
                if j.get("type") != "fixed"
            }
            self.assertEqual(
                set(q), {n for n, j in js.items() if j.find("mimic") is None}
            )
            for n, j in js.items():
                m = j.find("mimic")
                lim = j.find("limit")
                if m is not None:
                    master = m.get("joint")
                    self.assertIn(master, q)
                    a, b = float(m.get("multiplier", "1")), float(m.get("offset", "0"))
                    ml = js[master].find("limit")
                    vals = [a * float(ml.get(k)) + b for k in ("lower", "upper")]
                    self.assertGreaterEqual(min(vals), float(lim.get("lower")) - 1e-10)
                    self.assertLessEqual(max(vals), float(lim.get("upper")) + 1e-10)
                    x = a * q[master] + b
                else:
                    x = q[n]
                self.assertTrue(math.isfinite(x))
                if j.get("type") != "continuous":
                    self.assertLessEqual(float(lim.get("lower")) - 1e-10, x)
                    self.assertLessEqual(x, float(lim.get("upper")) + 1e-10)

    def test_sensor_frame_conventions(self):
        root = read("vision_kit")
        js = {j.find("child").get("link"): j for j in root.findall("joint")}

        def fk(n):
            if n not in js:
                return np.zeros(3), np.eye(3)
            j = js[n]
            a, b = fk(j.find("parent").get("link"))
            p, r = origin(j)
            return a + b @ p, b @ r

        for side, axis in (
            ("front", [1, 0, 0]),
            ("rear", [-1, 0, 0]),
            ("left", [0, 1, 0]),
            ("right", [0, -1, 0]),
        ):
            _, r = fk(f"camera_{side}_color_optical_frame")
            np.testing.assert_allclose(r[:, 2], axis, atol=1e-9)
            np.testing.assert_allclose(r[:, 1], [0, 0, 1], atol=1e-9)
        for n in ("lidar_front", "lidar_rear", "imu_body_link"):
            np.testing.assert_allclose(fk(n)[1][:, 2], [0, 0, -1], atol=1e-9)
        p, r = fk("head_left_camera_frame_optical")
        p2, r2 = fk("head_right_camera_frame_optical")
        np.testing.assert_allclose(r.T @ (p2 - p), [0.063, 0, 0], atol=1e-9)
        np.testing.assert_allclose(r, r2, atol=1e-9)
        c = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())[
            "coordinate_conventions"
        ]
        self.assertEqual(c["camera_optical"]["depth"], "optical_z_m")
        self.assertEqual(c["lidar"]["angle_zero"], "+x")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--package-root", type=Path, default=ROOT)
    args, rest = parser.parse_known_args()
    ROOT = args.package_root.resolve()
    unittest.main(argv=[sys.argv[0], *rest], verbosity=2)
