# Developer guide

## 1. Resource ownership

| Resource | Authority / update policy |
| :--- | :--- |
| urdf/components, config | Mechanical Xacro sources and YAML |
| urdf/mfr3duo_*.urdf | Generated static descriptions |
| mjcf/components, mjcf/variants | Native XML, common variant fragments in components/shared |
| meshes | Component geometry: visual/dae, visual/obj, visual/stl where needed, collision |
| ASSET_MANIFEST.json | Upstream identity, license, hashes and mesh derivation |

Mesh files are organized by component and purpose. DAE sources live in
visual/dae, material-separated OBJ and LOD in visual/obj, and original
STL in collision or visual/stl where appropriate. A mesh used for both
purposes (e.g. ZED Mini) is stored once. The root manifest contains both
provenance entries and the mesh_derivation mapping (schema 2).

Use short component or product-family names for local directories and
matching names for internal assembly Xacro files and macros. Preserve
original mesh basenames, exact upstream provenance and product identities.
Native mesh asset IDs follow component[_part]_{visual|collision}[_index][_lod].
A source mesh used for distinct visual and collision roles has separate
asset IDs when the native import parameters differ. These IDs, component
paths and internal assembly macros are implementation details; the public
model entry points, joint/body/link/frame/geom/site, actuator, sensor and
reference-state names remain stable. Consumers should not bind to mesh IDs.

The portable mechanical contract (Xacro/YAML) is authoritative for shared
mechanical parameters. Native XML is reviewed against that contract;
engine-specific actuators, solver settings and contacts remain native.
Native assembly variants share common XML fragments without a generator
or runtime abstraction. Left/right naming and variant-specific tool and
sensor assembly are explicit to preserve the public model contract.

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
For a new or changed DAE, use the converter to generate candidate files
in a separate directory; review the material table, geometry and LOD
before updating the asset manifest and model references. Do not infer
redistribution permission from a matching digest.
Source COLLADA coordinates are preserved rather than applying Assimp's
default up-axis correction. Retain original license text and change
notices when updating source assets.

## 4. Test gates

Qualification support is not an application API. The former examples/ consumer lives in test/support; do not import it as a downstream runtime. A future user-facing tool/ directory is reserved for independently designed tools, not test fixtures.

| Gate | Scope |
| :--- | :--- |
| ROS description and physics contract | Static generation, model structure, limits and inertia |
| Native model and equivalence | Two variants, 200 poses, 26,700 frame comparisons; direct axis, range, mimic, reference state, collision geometry and visual-source checks |
| Native motion | 14 physical cases with the independent motion probe |
| RMQ motion | 48 joint motion cases across two startup trajectories and eight lift disturbance cases |
| RMQ grip | Seven force requests and four injected faults |
| Parameter and sensor contracts | Frozen ledger, change identities, startup controls, frame bindings and known targets |
| Grasp and shared grasp | Known-pose free-body fixtures |
| Runtime and sensors | Input validation, fault injection, CPU sensor outputs |
| Provenance | Original and derived hashes, retained license text |

Run native tests with the locked environment:

```bash
export MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1
uv run --locked python scripts/verify_assets.py
for suite in asset_provenance mjcf equivalence motion grasp shared_grasp mjcf_fixture sensors sv_authority sensor_contract rmq_motion rmq_grip; do
  uv run --locked python "test/test_${suite}.py" || exit 1
done
```

Run these commands from the checkout root with Python assertions enabled.
The [five-minute OSMesa check](simulation-parameters.md#rmq-qualification-overlay)
runs separately on the qualification host. Its throughput thresholds depend on
the CPU and renderer. The archived grip comparison intentionally reports peak
violations and is excluded from the passing suite.

For a full ROS workspace CTest run, set
MFR3DUO_ENABLE_MJCF_TESTS=ON and
MFR3DUO_MJCF_PYTHON to the checkout's .venv/bin/python.
The default ROS build does not require MuJoCo. Run
colcon test-result --verbose to inspect the actual result.

CI runs ROS and native jobs on push and pull request; the ROS job checks
RViz startup in an isolated virtual display after installation. The installed share includes scripts/view_model.py.
Maintenance tools and tests stay in the checkout. Run test/test_sv_authority.py
with --package-root pointing to the relocated share, including docs and config. Do not commit research logs or local environments.
