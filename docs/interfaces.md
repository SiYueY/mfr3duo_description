# Interface reference

## 1. Model contract

The public identity of a model element is its URDF link or joint name,
native body/joint/sensor name, or declared configuration key. Units
are SI: m, rad, s, N and N·m. The URDF root is base_link; the native
model adds floating_base. Initialize from the reference state before
motion. Mimic followers are not independent commands.

## 2. Native control

| Actuator group | Control input | Unit |
| :--- | :--- | :--- |
| tmrv0_2_joint_0…3 | Motor torque | N·m |
| franka_spine_vertical_joint | Motor force | N |
| Fourteen FR3 joints | Position-servo target | rad |
| Robotiq master joints | Position-servo target | rad |

The variant actuator.xml files define the actual limits and gains.
Do not treat all ctrl values as joint angles. The internal qualification consumer
applies bias compensation, requires a 1 ms model and checks the
supported actuator layout. Custom scenes with additional DOFs must
extend the reference keyframe or explicitly initialize those DOFs.

## 3. State and force

Native sensors expose joint position, velocity and actuator effort,
flange/TCP pose and velocity, flange reaction wrench, and IMU values.
The TCP sites are nominal research grasp references. Raw flange wrench
includes gravity, inertia and reaction forces. External-arm effort in
the qualification helper sums environment contact and applied body-wrench Jacobian
projections; direct generalized loads are separate. Neither estimate
implements a libfranka observer.

## 4. Perception

| Stream | Data semantics |
| :--- | :--- |
| RGB | uint8, optical frame X right, Y down, Z forward |
| Depth | float32 optical Z in metres; invalid NaN |
| LiDAR | 1651 nominal rays, local XY, angle from +X about +Z, metres |
| Point cloud | Local LiDAR coordinates; invalid NaN |
| IMU | Local specific force (m/s²), angular velocity (rad/s) |

The consumer uses environment-only LiDAR self filtering. Intrinsics,
frame IDs, ranges and noise are declared in config/sensors.yaml for the native diagnostic raster;
config/sensors_sv.yaml is the frozen effective 640×480 observation raster.
Resizing preserves vertical projection and uses centered pinhole intrinsics. These are synthetic
measurement parameters, not calibration of a particular device.

## 5. Finite qualification output

| File | Contract |
| :--- | :--- |
| latest.npz | Latest independently sampled arrays |
| timestamps.json | Simulation capture and wall-clock delivery records |
| result.json | Stream metadata, counts, delays and throughput |

Camera batches share one capture snapshot. State, LiDAR and IMU sample
independently. A latest-value collection is not a synchronized observation.

| Metric | Included interval |
| :--- | :--- |
| physics_rtf (legacy rtf) | Physics loop only |
| delivery_rtf | Physics loop plus camera drain |
| output_rtf | Delivery plus arrays and timestamps serialization |

Initialization and final result.json serialization are excluded from
output_rtf. None of these measures guarantees hard real-time behavior.

See [the frozen SV contract](simulation-contract.md) for 500 Hz state,
100 Hz IMU, 30 Hz LiDAR, and the 20/30 Hz offline and reduced-rate runtime
policies. These are not defaults or guarantees of the finite helper.
