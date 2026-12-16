# MFR3Duo Description

Portable robot description and simulation assets for the **Mobile FR3 Duo**.
The package provides two configurations in ROS-compatible URDF/Xacro and
native MuJoCo MJCF. All geometry is included; no external robot description
package or runtime conversion is required.

[![Model qualification](https://github.com/SiYueY/mfr3duo_description/actions/workflows/qualification.yml/badge.svg?branch=main)](https://github.com/SiYueY/mfr3duo_description/actions/workflows/qualification.yml)
[![License: Apache-2.0](https://img.shields.io/badge/License-Apache--2.0-blue.svg)](LICENSE)

## Configurations

| Configuration | Equipment |
| :--- | :--- |
| `base` | Mobile FR3 Duo: mobile base, vertical spine, head and two FR3 v2.1 arms |
| `vision_kit` | Mobile FR3 Duo reference setup: Base, two Robotiq 2F-85 grippers, RGB-D and stereo cameras, LiDAR and IMU |

The two configurations follow the official [Robot Models & Simulation](https://franka.de/models-and-simulation) release assemblies (not every optional end-effector in the upstream Xacro).

Each configuration has a static URDF, a standalone MJCF robot and a floor
scene. Use the named reference pose before simulating the arms.

## Quick start

**ROS 2 Humble · Ubuntu 22.04**

Clone into a ROS workspace's `src` directory. From the workspace root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select mfr3duo_description
source install/setup.bash
ros2 launch mfr3duo_description display.launch.py configuration:=vision_kit
```

**Native MuJoCo · Linux x86-64**

From the source checkout, with [uv](https://docs.astral.sh/uv/) installed:

```bash
sudo apt-get install libosmesa6 libgl1
uv sync --locked
uv run --locked python scripts/view_model.py --variant vision_kit
```

The launcher loads the named reference keyframe and reference controls before opening the native viewer; a graphical display is required. It is not a gravity-compensated teleoperation tool. MuJoCo does not require ROS. The Python environment is managed by uv;
ROS tools continue to use their system Python.

## Documentation

| Document | Purpose |
| :--- | :--- |
| [User guide](docs/user-guide.md) | Installation, entry points, display and simulation |
| [Model reference](docs/model-reference.md) | Mechanical, inertial, contact and sensor assumptions |
| [Interface reference](docs/interfaces.md) | Names, units, actuation, observations and timing |
| [Parameter design and sources](docs/simulation-parameters.md) | Source decisions, conflicts, control constants and evidence limits |
| [Frozen simulation contract](docs/simulation-contract.md) | Selected parameters, provenance, runtime operating boundaries |
| [Compatibility](docs/compatibility.md) | Qualified platforms and limitations |
| [Developer guide](docs/maintenance.md) | Resource maintenance, tests and CI |
| [Release policy](docs/release.md) | Versioning and release criteria |

This is an independent nominal research model, not a manufacturer-certified
hardware description or a robot controller.

## License

Project contributions are licensed under [Apache-2.0](LICENSE).
Third-party copyright, attribution and license terms are retained in
[NOTICE](NOTICE); the [asset manifest](ASSET_MANIFEST.json) identifies
each imported or derived resource. No vendor endorsement is implied.

See [CONTRIBUTING.md](CONTRIBUTING.md) for contribution requirements.
