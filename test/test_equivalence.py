"""Compare native and portable mechanical contracts for every configuration."""

import argparse
import json
import math
import xml.etree.ElementTree as E
from pathlib import Path

import mujoco as m
import numpy as np
import yaml


def origin(e):
    T = np.eye(4)
    o = e.find("origin")
    if o is None:
        return T
    x, y, z = map(float, o.get("rpy", "0 0 0").split())
    a, b, c = np.cos([x, y, z])
    d, f, g = np.sin([x, y, z])
    T[:3, :3] = [
        [c * b, c * f * d - g * a, c * f * a + g * d],
        [g * b, g * f * d + c * a, g * f * a - c * d],
        [-f, b * d, b * a],
    ]
    T[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
    return T


def verify_joint_contract(model, robot, variant, reference_state):
    """Compare joint semantics rather than inferring them from sampled FK."""
    expected_mimics = {}
    independent = {}
    for joint in robot.findall("joint"):
        kind = joint.get("type")
        if kind == "fixed":
            continue
        name = joint.get("name")
        joint_id = model.joint(name).id
        joint_type = (
            m.mjtJoint.mjJNT_SLIDE if kind == "prismatic" else m.mjtJoint.mjJNT_HINGE
        )
        assert model.jnt_type[joint_id] == joint_type, name
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        np.testing.assert_allclose(
            model.jnt_axis[joint_id], axis, atol=1e-10, rtol=0, err_msg=name
        )
        assert bool(model.jnt_limited[joint_id]) == (kind != "continuous"), name
        if kind != "continuous":
            limit = joint.find("limit")
            expected_range = [float(limit.get(key)) for key in ("lower", "upper")]
            np.testing.assert_allclose(
                model.jnt_range[joint_id],
                expected_range,
                atol=1e-10,
                rtol=0,
                err_msg=name,
            )
        mimic = joint.find("mimic")
        if mimic is None:
            independent[name] = reference_state[name]
        else:
            master = mimic.get("joint")
            expected_mimics[(joint_id, model.joint(master).id)] = [
                float(mimic.get("offset", "0")),
                float(mimic.get("multiplier", "1")),
                0,
                0,
                0,
            ]
    assert set(independent) == set(reference_state), variant
    actual_mimics = {}
    for eq_id in range(model.neq):
        assert model.eq_type[eq_id] == m.mjtEq.mjEQ_JOINT, variant
        key = (int(model.eq_obj1id[eq_id]), int(model.eq_obj2id[eq_id]))
        assert key not in actual_mimics, key
        actual_mimics[key] = model.eq_data[eq_id, :5]
        assert model.eq_active0[eq_id], key
    assert actual_mimics.keys() == expected_mimics.keys(), variant
    for key, value in expected_mimics.items():
        np.testing.assert_allclose(actual_mimics[key], value, atol=1e-12, rtol=0)
    reference = model.key("reference").qpos
    for name, value in independent.items():
        index = model.jnt_qposadr[model.joint(name).id]
        np.testing.assert_allclose(
            reference[index], value, atol=1e-10, rtol=0, err_msg=name
        )
    for (follower, master), coefficients in expected_mimics.items():
        follower_position = reference[model.jnt_qposadr[follower]]
        master_position = reference[model.jnt_qposadr[master]]
        np.testing.assert_allclose(
            follower_position,
            coefficients[0] + coefficients[1] * master_position,
            atol=1e-10,
            rtol=0,
        )


def verify_geometry_contract(package_root, robot, variant):
    """Verify the source geometry contract before native convex processing."""
    spec = m.MjSpec.from_file(str(package_root / "mjcf" / f"scene_{variant}.xml"))
    meshes = {mesh.name: mesh for mesh in spec.meshes}
    geoms = {geom.name: geom for geom in spec.geoms}
    manifest = json.loads((package_root / "ASSET_MANIFEST.json").read_text())
    sources = manifest["mesh_derivation"]["source_meshes"]
    expected_collisions = set()
    expected_visual_meshes = []
    actual_visual_meshes = []

    def package_path(filename):
        return (
            (package_root / "mjcf" / filename)
            .resolve()
            .relative_to(package_root)
            .as_posix()
        )

    def compare_pose(geom, urdf_element):
        transform = origin(urdf_element)
        rotation = np.zeros(9)
        m.mju_quat2Mat(rotation, geom.quat)
        np.testing.assert_allclose(
            geom.pos, transform[:3, 3], atol=1e-10, rtol=0, err_msg=geom.name
        )
        np.testing.assert_allclose(
            rotation.reshape(3, 3),
            transform[:3, :3],
            atol=1e-10,
            rtol=0,
            err_msg=geom.name,
        )

    for link in robot.findall("link"):
        link_name = link.get("name")
        for index, collision in enumerate(link.findall("collision")):
            name = f"{link_name}_collision_{index}"
            expected_collisions.add(name)
            geom = geoms[name]
            assert geom.group == 3 and geom.parent.name == link_name, name
            compare_pose(geom, collision)
            shape = collision.find("geometry")[0]
            if shape.tag == "mesh":
                assert geom.type == m.mjtGeom.mjGEOM_MESH, name
                mesh = meshes[geom.meshname]
                path = shape.get("filename").removeprefix(
                    "package://mfr3duo_description/"
                )
                assert package_path(mesh.file) == path, name
                np.testing.assert_allclose(
                    mesh.scale,
                    np.fromstring(shape.get("scale", "1 1 1"), sep=" "),
                    atol=1e-12,
                    rtol=0,
                )
            elif shape.tag == "box":
                assert geom.type == m.mjtGeom.mjGEOM_BOX, name
                np.testing.assert_allclose(
                    geom.size,
                    np.fromstring(shape.get("size"), sep=" ") / 2,
                    atol=1e-12,
                    rtol=0,
                )
            elif shape.tag == "cylinder":
                assert geom.type == m.mjtGeom.mjGEOM_CYLINDER, name
                np.testing.assert_allclose(
                    geom.size[:2],
                    [float(shape.get("radius")), float(shape.get("length")) / 2],
                    atol=1e-12,
                    rtol=0,
                )
            elif shape.tag == "sphere":
                assert geom.type == m.mjtGeom.mjGEOM_SPHERE, name
                np.testing.assert_allclose(
                    geom.size[0], float(shape.get("radius")), atol=1e-12, rtol=0
                )
            else:
                raise AssertionError(f"unsupported collision geometry: {name}")
        for visual in link.findall("visual"):
            shape = visual.find("geometry/mesh")
            if shape is None:
                continue
            path = shape.get("filename").removeprefix("package://mfr3duo_description/")
            if path in sources:
                for part in sources[path]["parts"]:
                    expected_visual_meshes.append((link_name, part["file"]))
            else:
                expected_visual_meshes.append((link_name, path))
    assert expected_collisions == {
        geom.name for geom in spec.geoms if geom.group == 3
    }, variant
    material_parts = {
        part["file"]: part for source in sources.values() for part in source["parts"]
    }
    for geom in spec.geoms:
        if geom.group != 2 or not geom.meshname:
            continue
        path = package_path(meshes[geom.meshname].file)
        actual_visual_meshes.append((geom.parent.name, path))
        if path in material_parts:
            np.testing.assert_allclose(
                geom.rgba,
                material_parts[path]["rgba"],
                atol=1e-6,
                rtol=0,
                err_msg=geom.name,
            )
    assert sorted(expected_visual_meshes) == sorted(actual_visual_meshes), variant
    print(
        f"PASS: {variant}: {len(expected_collisions)} collision geometries and {len(actual_visual_meshes)} visual mesh references",
        flush=True,
    )


def main(R):
    reference_states = yaml.safe_load((R / "config/reference_state.yaml").read_text())[
        "reference_state"
    ]
    out = []
    for v in ("base", "vision_kit", "franka_hand"):
        root = E.parse(R / "urdf" / f"mfr3duo_{v}.urdf").getroot()
        a = m.MjModel.from_xml_path(str(R / "mjcf" / f"scene_{v}.xml"))
        verify_joint_contract(a, root, v, reference_states[v])
        verify_geometry_contract(R, root, v)
        d = m.MjData(a)
        joints = {j.find("child").get("link"): j for j in root.findall("joint")}
        rng = np.random.default_rng(20261214)
        mp = mr = mi = mm = 0.0
        for link in root.findall("link"):
            name = link.get("name")
            i = link.find("inertial")
            bid = a.body(name).id
            if i is None:
                assert a.body_mass[bid] == 0
                continue
            mass = float(i.find("mass").get("value"))
            q = origin(i)
            z = {k: float(x) for k, x in i.find("inertia").attrib.items()}
            inertia_tensor = (
                q[:3, :3]
                @ np.array(
                    [
                        [z["ixx"], z["ixy"], z["ixz"]],
                        [z["ixy"], z["iyy"], z["iyz"]],
                        [z["ixz"], z["iyz"], z["izz"]],
                    ]
                )
                @ q[:3, :3].T
            )
            r = np.zeros(9)
            m.mju_quat2Mat(r, a.body_iquat[bid])
            r = r.reshape(3, 3)
            mi = max(
                mi,
                float(
                    np.max(abs(inertia_tensor - r @ np.diag(a.body_inertia[bid]) @ r.T))
                ),
            )
            mm = max(mm, abs(mass - a.body_mass[bid]))
            assert np.max(abs(a.body_ipos[bid] - q[:3, 3])) < 1e-12
        for s in range(100):
            m.mj_resetData(a, d)
            d.qpos[3] = 1
            values = {}
            for j in joints.values():
                n = j.get("name")
                t = j.get("type")
                if t == "fixed" or j.find("mimic") is not None:
                    continue
                lim = j.find("limit")
                lo, hi = (
                    (-math.pi, math.pi)
                    if t == "continuous"
                    else (float(lim.get("lower")), float(lim.get("upper")))
                )
                values[n] = rng.uniform(lo, hi)
            for j in joints.values():
                mi0 = j.find("mimic")
                if mi0 is not None:
                    values[j.get("name")] = values[mi0.get("joint")] * float(
                        mi0.get("multiplier", "1")
                    ) + float(mi0.get("offset", "0"))
            for n, x in values.items():
                d.qpos[a.jnt_qposadr[a.joint(n).id]] = x
            m.mj_forward(a, d)
            cache = {"base_link": np.eye(4)}

            def fk(n):
                if n not in cache:
                    j = joints[n]
                    h = origin(j)
                    k = np.eye(4)
                    t = j.get("type")
                    if t != "fixed":
                        ax = np.array(
                            list(map(float, j.find("axis").get("xyz").split()))
                        )
                        x = values[j.get("name")]
                        if t == "prismatic":
                            k[:3, 3] = ax * x
                        else:
                            u = ax / np.linalg.norm(ax)
                            X = np.array(
                                [[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]]
                            )
                            k[:3, :3] = (
                                np.eye(3)
                                + math.sin(x) * X
                                + (1 - math.cos(x)) * (X @ X)
                            )
                    cache[n] = fk(j.find("parent").get("link")) @ h @ k
                return cache[n]

            for link in root.findall("link"):
                n = link.get("name")
                T = fk(n)
                b = d.body(n)
                mp = max(mp, float(np.linalg.norm(b.xpos - T[:3, 3])))
                mr = max(mr, float(np.max(abs(b.xmat.reshape(3, 3) - T[:3, :3]))))
        r = {
            "variant": v,
            "samples": 100,
            "frame_comparisons": 100 * len(root.findall("link")),
            "max_translation_m": mp,
            "max_rotation_matrix_entry_error": mr,
            "max_inertia_tensor_entry_error_kg_m2": mi,
            "max_mass_error_kg": mm,
        }
        assert mp < 1e-9 and mr < 1e-9 and mi < 1e-7 and mm < 1e-12, r
        out.append(r)
        print(r, flush=True)
    print("PASS:", sum(x["frame_comparisons"] for x in out), "frame comparisons")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--package-root", type=Path, default=Path(__file__).resolve().parents[1]
    )
    main(parser.parse_args().package_root.resolve())
