# User guide

## 1. Supported environment

| Consumer | Qualified baseline |
| :--- | :--- |
| ROS 2 | Humble on Ubuntu 22.04 (amd64) |
| MuJoCo | 3.17.0 on Linux x86-64; CPython 3.12.12 for qualification tools |
| Headless rendering | Mesa OSMesa software OpenGL |

The two consumers are independent. Neither needs the other installed.
See [compatibility](compatibility.md) for the qualification boundary.

## 2. ROS 2 installation

In an existing ROS 2 workspace:

```bash
cd ~/ros2_ws/src
git clone https://github.com/SiYueY/mfr3duo_description.git
cd ..
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select mfr3duo_description
source install/setup.bash
ros2 launch mfr3duo_description display.launch.py configuration:=vision_kit
```

The launch arguments are `configuration` (base or vision_kit),
`gui` (joint-state GUI), and `rviz` (viewer). The last two accept true or false.
Set both false for description and TF publication without a display.
For a robot or simulator that already publishes /joint_states, use
`publish_joint_states:=false` to disable both local joint-state publishers.
The robot state publisher then consumes external states without a competing publisher.

Use `ros2 pkg prefix --share mfr3duo_description` to locate installed assets.
Resolve URDF package URIs against that share directory. The Xacro entry
point is `urdf/mfr3duo.urdf.xacro` with the same configuration argument.

## 3. Model entry points

| Configuration | URDF | Native robot / floor scene |
| :--- | :--- | :--- |
| Base | `urdf/mfr3duo_base.urdf` | `mjcf/mfr3duo_base.xml` / `mjcf/scene_base.xml` |
| Vision Kit | `urdf/mfr3duo_vision_kit.urdf` | `mjcf/mfr3duo_vision_kit.xml` / `mjcf/scene_vision_kit.xml` |

Preserve the relative directory layout when copying assets. Native XML
includes and mesh paths are relative; no Xacro or URDF conversion is needed.

## 4. Native Python environment

Install uv from its [official documentation](https://docs.astral.sh/uv/).
Run the following from a source checkout (or a writable copy of the installed share directory):

```bash
sudo apt-get install libosmesa6 libgl1
uv sync --locked
uv run --locked python scripts/view_model.py --variant vision_kit
```

uv installs the pinned interpreter if needed and manages `.venv`.
Interactive rendering requires a working graphical display. Headless OSMesa
is used for qualification, not the interactive viewer. The launcher initializes the reference keyframe and control targets before opening
the native viewer. Raw python -m mujoco.viewer starts from default coordinates
and is not a supported robot startup path. The viewer is not a compensated controller.
The project is not a Python distribution; uv installs dependencies only.
Do not install these packages into the ROS system interpreter. If an existing
UV_DEFAULT_INDEX environment variable overrides the project index, use
`uv sync --locked --default-index https://pypi.org/simple` and the same
index option with uv run. The lockfile uses public PyPI.

To load a native model directly:

```python
import mujoco

model = mujoco.MjModel.from_xml_path("mjcf/scene_vision_kit.xml")
data = mujoco.MjData(model)
key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "reference")
mujoco.mj_resetDataKeyframe(model, data, key)
mujoco.mj_forward(model, data)
```

This initializes the model, not a complete gravity-compensated controller.
See the [interface reference](interfaces.md) before setting controls.

## 5. Headless sensor qualification profiles

| Profile | Image streams | Image rate (Hz) | Resolution scale | LiDAR (Hz) | IMU (Hz) |
| :--- | ---: | ---: | ---: | ---: | ---: |
| Physics | 0 | 0 | — | 0 | 0 |
| Navigation | 8 | 5 | 0.25 | 30 | 100 |
| Manipulation | 7 | 5 | 0.25 | 0 | 100 |
| Learning | 4 | 10 | 0.25 | 0 | 0 |
| Full Sensor | 15 | 1 | 1.0 | 30 | 100 |

These are legacy finite diagnostic profiles, not the selected SV operating
profiles. All listed profiles sample state at 100 Hz. Image rates are nominal simulation
sampling targets, not hardware specifications. Only Vision Kit supports
sensor profiles; Base supports Physics. Full Sensor is
a low-rate diagnostic mode, not a hard real-time guarantee.

The following source-checkout-only diagnostic (0.001–60 s per run) is
finite qualification code, not a distributed runtime or a teleoperation tool:

```bash
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 uv run --locked python test/support/mjcf_fixture.py --variant vision_kit --profile learning --seconds 6 --output /tmp/mfr3duo-demo
```

Output files: `latest.npz` (latest modality values),
`timestamps.json` (capture and delivery records), and `result.json`
(counts, intrinsics, latency and throughput). They do not constitute
a synchronized observation. See [interface reference](interfaces.md).

The frozen VGA sensor configuration and operating boundaries are described in
[simulation-contract.md](simulation-contract.md). For a 300-second run with
15 VGA streams at 0.5 Hz, follow the [separate OSMesa procedure](simulation-parameters.md#rmq-qualification-overlay)
from the source checkout. The legacy helper above accepts integer rates only.

## 6. Troubleshooting

| Symptom | Action |
| :--- | :--- |
| Missing ROS resources | Source the workspace install/setup.bash |
| Missing native meshes | Restore the full model directory layout |
| Invalid FR3 initialization | Reset to the reference keyframe |
| OSMesa unavailable | Install the system renderer before importing MuJoCo |
| Incompatible profile | Choose Physics or the Vision Kit model |
| Camera timeout | Terminate the consumer process before retrying |
