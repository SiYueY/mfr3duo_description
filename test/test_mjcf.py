#!/usr/bin/env python3
"""Native model qualification invariants. Run with MuJoCo 3.17.0."""

import argparse
import json
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
VARIANTS = {
    "base": (31, 30, 19, 0, 87, 0),
    "vision_kit": (43, 42, 21, 10, 115, 14),
}


class NativeModelTest(unittest.TestCase):
    def load(self, v):
        return mj.MjModel.from_xml_path(str(ROOT / "mjcf" / f"scene_{v}.xml"))

    def test_model_contract(self):
        self.assertEqual(mj.__version__, "3.17.0")
        for v, counts in VARIANTS.items():
            a = self.load(v)
            u = ET.parse(ROOT / "urdf" / f"mfr3duo_{v}.urdf").getroot()
            self.assertEqual((a.nq, a.nv, a.nu, a.neq, a.nsensor, a.ncam), counts)
            self.assertEqual(a.nbody, len(u.findall("link")) + 1)
            for link in u.findall("link"):
                b = a.body(link.get("name"))
                i = link.find("inertial")
                self.assertAlmostEqual(
                    float(b.mass[0]),
                    float(i.find("mass").get("value")) if i is not None else 0,
                    places=11,
                )
            d = mj.MjData(a)
            mj.mj_resetDataKeyframe(a, d, a.key("reference").id)
            mj.mj_forward(a, d)
            self.assertTrue(np.isfinite(d.sensordata).all())
            for j in u.findall("joint"):
                if j.get("type") == "fixed":
                    continue
                n = j.get("name")
                k = a.joint(n).id
                q = d.qpos[a.jnt_qposadr[k]]
                self.assertAlmostEqual(d.sensor(n + "_position").data[0], q, places=12)
                if j.get("type") != "continuous":
                    self.assertGreaterEqual(
                        q, float(j.find("limit").get("lower")) - 1e-10
                    )
                    self.assertLessEqual(q, float(j.find("limit").get("upper")) + 1e-10)
            for g in range(a.ngeom):
                if a.geom_group[g] in (2, 5):
                    self.assertEqual(int(a.geom_contype[g]), 0)
                    self.assertEqual(int(a.geom_conaffinity[g]), 0)
            self.assertTrue(np.all(a.body_mass >= 0))

    def test_pad_contact_contract(self):
        for variant, expected in (("base", 0), ("vision_kit", 4)):
            a = self.load(variant)
            self.assertEqual(a.opt.cone, mj.mjtCone.mjCONE_PYRAMIDAL)
            self.assertEqual(a.opt.impratio, 1.0)
            count = 0
            for i in range(a.ngeom):
                name = mj.mj_id2name(a, mj.mjtObj.mjOBJ_GEOM, i)
                if "finger_tip_link_collision" in name or "finger_collision_" in name:
                    np.testing.assert_allclose(
                        a.geom_solimp[i], [0.99, 0.995, 0.001, 0.5, 2.0]
                    )
                    self.assertAlmostEqual(a.geom_solmix[i], 100.0)
                    np.testing.assert_allclose(a.geom_friction[i], [0.7, 0.005, 0.0001])
                    count += 1
            self.assertEqual(count, expected)

    def test_profile_contract(self):
        p = json.loads((ROOT / "config/mjcf_profiles.json").read_text())
        self.assertEqual(
            set(p["profiles"]),
            {"physics", "navigation", "manipulation", "learning", "full_sensor"},
        )
        s = yaml.safe_load((ROOT / "config/sensors.yaml").read_text())
        a = self.load("vision_kit")
        frames = {
            z["frame_id"]
            for d in s["devices"]
            if d["type"] == "camera"
            for z in d["streams"]
        }
        self.assertEqual(len(frames), 14)
        for f in frames:
            self.assertGreaterEqual(mj.mj_name2id(a, mj.mjtObj.mjOBJ_CAMERA, f), 0)
        for mode, c in p["profiles"].items():
            self.assertLessEqual(c["camera_hz"], 1000)
            self.assertGreater(c["image_scale"], 0)
            self.assertLessEqual(c["image_scale"], 1)
            self.assertEqual(c["state_hz"], 100)
            if mode == "full_sensor":
                self.assertEqual(c["camera_devices"], ["*"])
                self.assertFalse(c["visual_lod"])
            if mode == "physics":
                self.assertEqual(c["camera_hz"], 0)

    def test_mesh_asset_names(self):
        declared = set()
        referenced = set()
        for p in (ROOT / "mjcf").rglob("*.xml"):
            r = ET.parse(p).getroot()
            for asset in r.iter("mesh"):
                name = asset.get("name")
                self.assertRegex(
                    name, r"^[a-z][a-z0-9_]*_(visual|collision)(_[0-9]+)?(_lod)?$"
                )
                self.assertNotIn(name, declared)
                declared.add(name)
            referenced.update(e.get("mesh") for e in r.iter() if "mesh" in e.attrib)
        self.assertTrue(declared)
        self.assertEqual(declared, referenced)

    def test_relocated_assets(self):
        for p in (ROOT / "mjcf").rglob("*.xml"):
            r = ET.parse(p).getroot()
            for e in r.iter():
                if e.tag not in ("mesh", "include"):
                    continue
                f = e.get("file")
                if f is not None:
                    self.assertFalse(Path(f).is_absolute(), f)
                    self.assertTrue((ROOT / "mjcf" / f).is_file(), f)

    def test_state_and_external_load(self):
        from support.mjcf_fixture import Robot

        a = self.load("vision_kit")
        r = Robot(a)
        d = r.data
        r.target[r.spine] = 0.1
        for _ in range(1600):
            r.step()
        mj.mj_forward(a, d)
        out, applied, contact = r.external_effort()
        mj.mj_rnePostConstraint(a, d)
        # The free root translational generalized force is the sum of all
        # external Cartesian forces; compare independent RNE body wrench output.
        np.testing.assert_allclose(
            contact[:3],
            d.cfrc_ext[list(r.robot_bodies), 3:].sum(axis=0),
            atol=1e-7,
            rtol=1e-8,
        )
        b = a.body("left_robotiq_85_base_link").id
        d.xfrc_applied[b] = [3, -2, -4, 0.05, 0.02, 0.04]
        mj.mj_forward(a, d)
        total, applied, contact = r.external_effort()
        jp = np.zeros((3, a.nv))
        jr = jp.copy()
        mj.mj_jacBodyCom(a, d, jp, jr, b)
        expected = jp.T @ d.xfrc_applied[b, :3] + jr.T @ d.xfrc_applied[b, 3:]
        np.testing.assert_allclose(applied, expected, atol=1e-10)
        self.assertGreater(
            np.linalg.norm(r.state()["external_arm_torque_ground_truth"]), 0
        )
        self.assertEqual(sum(int(x.number) for x in d.warning), 0)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--package-root", type=Path, default=ROOT)
    a, rest = p.parse_known_args()
    ROOT = a.package_root.resolve()
    unittest.main(argv=[sys.argv[0], *rest], verbosity=2)
