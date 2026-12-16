# Model reference

## 1. Scope and authority

The nominal Mobile FR3 Duo v0.2 digital model is based on pinned
Franka description and ROS 2 resources. It is not hardware identification.
Xacro components and their YAML are authoritative for URDF; native MJCF
is maintained independently against the same mechanical contract.

| Configuration | Links | Joints | Nominal mass (kg) |
| :--- | ---: | ---: | ---: |
| Base | 74 | 73 | 176.758303 |
| Vision Kit | 193 | 192 | 180.762032 |

The official franka_simulation 0.1.0 base USD has no hand or installed
perception kit, while the reference USD contains the Robotiq and perception
assemblies. The upstream franka_description 2.9.0 Xacro independently
defaults to hand=true, ee_id=franka_hand; that configurable option is not
a separate maintained release assembly here.
The two published USD joint inventories match the respective 24 and 36
non-fixed URDF joints. The Vision Kit authored USD mass (179.152 kg) differs
from this package by approximately 1.610 kg because the nominal inertial
policy here adds modeled sensor and attachment masses; it is not an exact
USD dynamics reproduction.

The figures are sums of modeled inertial masses, not measured system
weights. The 225 kg prototype manual figure is not substituted for
the pinned digital model.

## 2. Mechanical description

URDF expresses geometry, joint transforms, mass properties, joint limits
and standard dynamics. Franka-specific drive coefficients and
position-dependent limits remain in component YAML. Consumers must
implement those limits where applicable.

The wheel cylinder inertia is aligned with its spin axis. Original base
aggregate and rocker inertias are retained. Optional sensor masses are
additive to the bare digital model. D405/D455 masses are 58/116 g (D400
datasheet 337029-017, March 2026, tables 3-53/54); their inertias use
uniform collision-box estimates. The nominal Robotiq adapter is 10 g,
SICK NANS3-AAAZ30AN1 0.67 kg, ZED Mini ZED-121210 60 g, and OLV-IMU01
62 g (same-housing proxy). These inertias and attachment masses are
approximations, not calibrated measurements.

## 3. Actuation and initial state

The URDF spine has 0.85 m stroke, 0.1 m/s velocity and 100 N effort.
The interpretation of that effort as total actuator authority is
unverified. The earlier nominal motion probe used 0.1 m/s and 100 N feedback.
The selected SV controller contract uses 0–0.827 m, 0.3 m/s reference
velocity, 200 N feedback and 600 N total force bounds; the 0.32 m/s
velocity guard is a controller policy, not an MJCF hard speed limit.
The 0/5/10 kg load probes do not certify rated payload.

Use `config/reference_state.yaml` or the MJCF reference keyframe.
Mimic followers derive from their masters. All-zero FR3 positions
violate joint limits; the reference pose is not a collision-free
planning guarantee.

## 4. Collision and visual geometry

URDF retains original collision proxies. Four Robotiq inner-knuckle
and wrist casing pairs intersect in the proxies but not in sampled
original visual surfaces (minimum 1.11879 mm). The native contact policy
excludes those specific pairs, not opposing pads or external contacts.
Actual hardware clearance is unmeasured.

Native MJCF uses the original collision meshes and material-separated
visual derivatives. Optional LOD reduces rendering cost at the expense
of surface detail. Diffuse colors and material segmentation are
retained; exact original shader and normal appearance are not guaranteed.

Global native contact settings retain the pyramidal cone and impratio=1.
Four Robotiq fingertip meshes use local solimp=".99 .995 .001 .5 2" and solmix="100".
These are numerical contact settings, not identified material stiffness.
No adhesion, object weld or blanket collision disabling is used.

## 5. Sensor model

The Vision Kit defines 18 logical streams: eight RGB, seven Depth,
two LiDAR and one IMU. Calibration, sampling and noise parameters are
synthetic; hardware identification remains outside the package.
Sensor measurements use the frames and units in the
[interface reference](interfaces.md). Several base-mounted sensors
have inverted mounting orientations; do not infer optical orientation
from the body frame.

## 6. Qualification envelope

Known-pose, low-speed tests cover independent 80–240 g box/cylinder
grasping with Robotiq and top-down 240–480 g shared loads.
The centered 240 g shared-load fixture is a maintained regression.
A horizontal eccentric 240 g fixture failed orientation and placement
criteria and is not qualified. No arbitrary grasp, motion-planning
or real-hardware performance guarantee follows from these tests.

The frozen numerical authority and traceability, including the SV runtime
controller contract and effective sensors, are in
[simulation-contract.md](simulation-contract.md). The XML implements the
compiled fields; URDF retains original nominal mechanical descriptions. See [compatibility](compatibility.md) for platform limits.
