# Native MuJoCo models

The native robot models and floor scenes are standalone MJCF resources
for MuJoCo 3.17.0. No runtime URDF conversion or ROS dependency is needed.

## Entry points and layout

| Configuration | Robot | Scene |
| :--- | :--- | :--- |
| Base | mfr3duo_base.xml | scene_base.xml |
| Vision Kit | mfr3duo_vision_kit.xml | scene_vision_kit.xml |
| Franka Hand | mfr3duo_franka_hand.xml | scene_franka_hand.xml |

Shared component trees are in components/; variant assembly, actuation,
equality, contact and sensor definitions are in variants/. All original
and derived meshes are in the package-level meshes/ tree. The shared/
fragments hold identical native body elements used by multiple variants.
Preserve the relative directory structure.

## Initialization and control

Reset to the named reference keyframe before stepping. A default all-zero
FR3 state is invalid. Extra scene DOFs require an extended keyframe
or explicit initial state. Motor and position-servo commands are mixed;
see the [interface reference](../docs/interfaces.md).

## Render groups

| Group | Geometry |
| ---: | :--- |
| 0 | Environment |
| 1 | Calibration targets |
| 2 | Complete visual meshes |
| 3 | Physical collision meshes |
| 4 | Measurement sites |
| 5 | Optional visual LOD |

Select group 2 or 5 for images, not both. Neither participates in
physical contact. LOD is not suitable for precision visual metrology.

## Reference consumer

From the package root:

```bash
uv sync --locked
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 uv run --locked python examples/mjcf_runtime.py --profile learning --seconds 6 --output /tmp/mfr3duo-demo
```

See the [user guide](../docs/user-guide.md) for profiles and outputs,
the [model reference](../docs/model-reference.md) for contact and
qualification assumptions, and the [developer guide](../docs/maintenance.md)
for tests and resource maintenance.
