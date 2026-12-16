# Frozen nominal simulation contract

SV-07 (2026-12-16) froze the nominal bounded simulation design at
mfr3duo_description 33b4c530ad118e9d3bedbcee68fe16eef35a4d35. RMQ implements
that design. The contract is not a claim of hardware identification,
hard realtime operation or arbitrary task performance.

See [parameter design and sources](simulation-parameters.md) for source corrections, selection rationale and archive paths. Design freeze alone does not approve release.

## Sources and application

The canonical numerical ledger is
[PARAMETER_AUTHORITY.csv.gz](../config/qualification/PARAMETER_AUTHORITY.csv.gz).
It contains 14,698 records (gzip transport only; uncompressed SHA-256
93ded691d731b100621efc54245316cbebfe8e01b6c4aa4e50f486bac29b6d2c).
Each row states source, source class, rationale, qualification, limitation and
scope. The frozen review, index, 198-field delta and operating-rate decision
are in config/qualification. These are compact design contracts, not raw
research logs. References are historical upstream and study anchors; the
complete original experiment archive remains external.

| Scope | Application |
| --- | --- |
| COMPILED_SELECTED_MODEL | 14,201 fields of the two native models |
| SV_EFFECTIVE_SENSOR_CONFIG | 230 fields of config/sensors_sv.yaml |
| REFERENCE_KEYFRAME | Reference configuration; controls recomputed for selected gains |
| LEGACY_PROFILE / REFERENCE_METADATA | Historical profiles and official/source metadata, not runtime control |
| SELECTED_FAMILY_OR_CONTRACT / SELECTED_RUNTIME_CONSTANT / RUNTIME_OPERATING_BOUNDARY | Consumer requirements, not native controller implementation |

FR3 Candidate B gains and armature are EBiM-derived simulation parameters,
not Franka hardware gain specifications. Robotiq passive armature,
damping and friction loss are EBiM-derived. The original URDF mechanics
are intentionally retained. Geometry, joint names, mass accounting, joint
limits, TMR and spine passive dynamics and contact/equality settings are unchanged.

The spine cascade and force/speed guards are project-tested control policies.
TMR uses an official Swerve kinematic algorithm with a project adapter,
finite steering speed, projected traction, odometry feedback and a per-step direction
threshold. The archived sources match Franka commit e3dc9aca. The checkout
uses a Python implementation of the same equations for qualification. Robotiq effort switching, low-force contact
guard, force proxy readiness, derating and fault policies are project
experiments. They must be implemented by the consumer, not silently
interpreted as native position servo behavior. The native viewer is not
a controller; use scripts/view_model.py to load the reference keyframe first.

## RMQ qualification overlay

The [current test policy](simulation-parameters.md#rmq-qualification-overlay)
defines a smooth start, an initial effort cap and a high-force reserve. These
are project test settings. They do not change the frozen SV archive, XML
actuators or a downstream runtime. The archived policy fails the separate
peak screen for requests of 30, 220 and 235 N.

## Perception and operation

- config/sensors.yaml describes native-raster synthetic pinhole geometry;
  config/sensors_sv.yaml is the selected 640×480 effective geometry at the
  same vertical FOV. Different aspect ratio changes horizontal FOV.
- 15 native image streams (8 RGB, 7 depth); 2 LiDAR scans and clouds;
  1 IMU. D455 nominal ideal simulated range 0.6–6 m. Depth is optical Z,
  invalid NaN, not Euclidean distance. Noise is synthetic, not measured.
- LiDAR uses 1651 rays, −137.5° to +137.5° in local XY from +X about +Z;
  invalid ranges and cloud points are NaN. IMU measures specific force.
- Optional registered depth must perform target-view visibility checks;
  it is not a native additional hardware stream. Ground-truth external
  generalized effort, direct applied effort and observer estimate are
  distinct; a hardware-equivalent observer is not provided.
- Physics 1 ms; selected state 500 Hz, IMU 100 Hz, LiDAR 30 Hz.
  EBiM Task3 camera_views sets an optional three-view render rate of
  20 Hz (disabled by default). Selecting 20 Hz for 15 images is a project
  policy. Dataset synchronization requires separate evidence. 30 Hz is hardware-reference capture intent. Preserve these
  frequencies in lossless non-realtime mode. Full-rate simultaneous
  realtime delivery was not achieved.
- On the tested host, SV selected CPU OSMesa 0.5 Hz (3 workers) and EGL
  1 Hz (1 worker) full-VGA operating profiles based on 24-second
  confirmation; these are measured bounds with margin, not universal
  guarantees. The legacy finite qualification helper is a latest-value
  queue, not the lossless runtime. Production optimization belongs in
  RoMuJoCo.

Run test/test_sv_authority.py with the pinned native environment to validate
the frozen bytes and all compiled and effective configuration fields.
