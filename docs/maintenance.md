# Developer guide

## 1. Resource ownership

| Resource | Authority / update policy |
| :--- | :--- |
| urdf/components, config | Mechanical Xacro sources and YAML |
| urdf/mfr3duo_*.urdf | Generated static descriptions |
| mjcf/components, mjcf/variants | Independently maintained native XML |
| meshes | Original attributed geometry |
| mjcf/meshes | Material-separated OBJ and optional LOD |
| ASSET_MANIFEST.json | Upstream identity, license and hashes |
| mjcf/mesh_sources.json | Source-to-derived mesh relationship |

Review both formats when changing transforms, inertias, joint limits,
mimic relations or collision geometry. Do not bulk regenerate over
native actuator or contact policies.

## 2. Dependencies

Use the ROS distribution interpreter for Xacro and colcon.
Use uv for native tools; do not maintain separate requirements files.

```bash
uv sync --locked
sudo apt-get install g++ libassimp-dev libosmesa6 libgl1
```

Mesh reproduction was qualified with Assimp 5.2.2. Changes in Assimp
or NumPy may change serialization. Review differences before updating
hashes; do not blindly refresh manifests.

## 3. Regeneration and verification

With ROS Humble sourced:

```bash
python3 scripts/generate_urdf.py
python3 scripts/generate_urdf.py --check
python3 scripts/verify_assets.py
uv run --locked python scripts/reproduce_meshes.py
uv run --locked python test/test_equivalence.py
```

The mesh tool builds in a temporary directory, reproduces indexed OBJ
and LOD, and checks exact hashes without modifying committed assets.
Source COLLADA coordinates are preserved rather than applying Assimp's
default up-axis correction. Retain original license text and change
notices when updating source assets.

## 4. Test gates

| Gate | Scope |
| :--- | :--- |
| ROS description and physics contract | Static generation, model structure, limits and inertia |
| Native model and equivalence | Three variants, 300 poses, 34,900 frame comparisons |
| Native motion | 21 physical cases |
| Grasp and shared grasp | Known-pose free-body fixtures |
| Runtime and sensors | Input validation, fault injection, CPU sensor outputs |
| Provenance | Original and derived hashes, retained license text |

Run native tests with the locked environment:

```bash
export MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1
for suite in mjcf equivalence motion grasp shared_grasp runtime sensor_runtime; do
  uv run --locked python "test/test_${suite}.py" || exit 1
done
```

For a full ROS workspace CTest run, set
MFR3DUO_ENABLE_MJCF_TESTS=ON and
MFR3DUO_MJCF_PYTHON to the checkout's .venv/bin/python.
The default ROS build does not require MuJoCo. Run
colcon test-result --verbose to inspect the actual result.

CI runs ROS and native jobs on push and pull request. Source tools
and tests are not installed; use --package-root to validate a relocated
installed resource tree. Do not commit research logs or local environments.
