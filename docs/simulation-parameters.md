# Simulation parameter design and source guide

Review of 572a633 against 33b4c53, 2026-12-16. This document governs interpretation of the archived source labels. It records the selected nominal design. Release approval is separate.

## How to trace a value

Use [the ledger](../config/qualification/PARAMETER_AUTHORITY.csv.gz) by exact Parameter key. Read Value, Unit, BaselineValue, Scope, Source, Reference, Rationale, Qualification and Limitation together. The [delta](../config/qualification/PARAMETER_CHANGES.json) has 198 changes. Its joint field means the actuator name for actuator rows and the joint owning the indexed DOF for dof rows. Sensor keys beginning sensors.yaml refer to [effective geometry](../config/sensors_sv.yaml) in the selected scope. For example:

~~~sh
gzip -dc config/qualification/PARAMETER_AUTHORITY.csv.gz | grep -E '^(base.dof.16.armature|fr3.armature|camera.observation_rate),'
~~~

* 14,201 compiled fields bind the two XML models before any controller changes. Recompile with MuJoCo 3.17.0, resolving names or numeric indices in the specified variant. Unchanged numbers inherit the pinned MJCF, including compiler defaults. The label BASE_MODEL_NOMINAL proves lineage only. For mesh identities follow [the manifest](../ASSET_MANIFEST.json) by path, project, commit and digest. Modified assets need upstream bytes to independently establish equivalence.
* 230 effective fields bind Vision Kit. Read native intrinsics in [sensors.yaml](../config/sensors.yaml). The top-level vendor source is a starting point only. Project projections, validity masks, synthetic noise and scheduling have separate origins below.
* 52 reference entries bind [reference_state.yaml](../config/reference_state.yaml), including metadata. The 36 physical metadata and 44 legacy profile entries retain historical context. Use the reference keyframe, zero velocities and initialized controls. A bare zero pose can violate arm limits. No guarantee for uninitialized viewer startup.
* The remaining 108 family records, 25 runtime constants and two measured rates are indexed below. Consumer policies require external code. Historical index paths PARAMETER_AUTHORITY.csv and sensors_selected.yaml map to the gzip ledger and sensors_sv.yaml. PARAMETERS.csv and REVIEW_RESULT.json belong to the external study archive. SV07_FINAL_FREEZE.json supersedes the old HOLD for bounded design only. Full-rate realtime remains unqualified. The archive's pending remarks reflect the date of that snapshot.

## Source keys and decisions

**B** — [baseline XML](https://github.com/SiYueY/mfr3duo_description/tree/33b4c530ad118e9d3bedbcee68fe16eef35a4d35/mjcf) and config. CS DECISION_MATRIX M01, M03–05 retain 176.758303 and 180.76203154608 kg. The 225 kg prototype has no verified mapping. Contact parameters act in pairs. Floor mixing can mask a wheel friction change. Keep the existing solver, timestep and contacts for comparability.

**E** — EBiM benchmark 161db49e9eafd34be31e5bdada72d8e2f796c16a. [Task3 controller](https://github.com/EBiM-Benchmark/benchmark/blob/161db49e9eafd34be31e5bdada72d8e2f796c16a/task3_mujoco/config.json#L46-L63) supplies Candidate B gains, [robot.xml arm and gripper joints](https://github.com/EBiM-Benchmark/benchmark/blob/161db49e9eafd34be31e5bdada72d8e2f796c16a/task3_mujoco/robot.xml#L114-L282) supply passive examples. FR3 damping and friction also match urdf/components/fr3/dynamics.yaml. The project selected this combination after PQ tracking and grasp checks. RP01 compared armatures 0, 0.1, 0.195 and reflected inertia with similar RMSE (0.00736–0.00738 rad). This supports compatibility, without establishing an optimum. Keep joint torque limits from the nominal model. Set reference arm control to q + bias/kp at rest. Do not import benchmark actuator limits wholesale.

**T** — TMR passive parameters inherit B. [EBiM Task1 joint definitions](https://github.com/EBiM-Benchmark/benchmark/blob/161db49e9eafd34be31e5bdada72d8e2f796c16a/task1_mujoco/robotiq_duo_full_scene_minimal_core/duo_full_scene_grasp.xml#L223-L249) corroborate caster, steering and rocker damping. Task3 robot.xml lines 22, 37, 48 gives 0, 0, 0.003 respectively. RP02 retained drive damping 5 (6/6 versus 2/6 at 0.5). USD drive gains are distinct from passive damping.

**K** — RMQ final_checks/unified.py, class Official, feedback mode. External SwerveKinematics supplies IK/FK. Source snapshot SHA-256 for cpp is eb5e173362ce0b348b5b7717528889bd91598b88754d564dfde9ded3c058f130 and for hpp e1f231b7c5ecfc52d2ee8df7d058887e1d0abeb3fc6030c17a0e33f1135290d5. The two archived files match [Franka Jazzy e3dc9aca](https://github.com/frankarobotics/franka_ros2/tree/e3dc9aca67ec0a8e0150bebe20ad6cbcf98fe50c/franka_mobile) byte for byte. The exact historical fetch revision is unknown. The new test implementation evaluates the same IK and two-wheel mean/cross-product FK in Python without an external binary. The project resets pose debt at zero command, applies bounded odometry correction, reverses when absolute wrapped error exceeds π/2 + 0.15 and projects traction by max(0, cos(error)). This is a per-step threshold without stored direction. The steering reference clips at 6 rad/s. Measured speed can exceed it. 20 rad/s is a trial criterion. Pre-steering in test_motion is a separate probe.

**S** — [physical metadata](../config/physical_model.yaml), R04245_EN and unified.py. Preserve URDF 0.85 m, 0.1 m/s, 100 N metadata. The prototype informed the 0.827 m and 0.3 m/s command envelope. The project added an outer position loop with target velocity feedforward and inner PI. For velocity error e in m/s, update I by 4000 e dt when |800 e + I| < 200 N, clamp to ±150 N. Thus Ki is N/m. Clip feedback to ±200 N. At |v| ≥ 0.32 m/s impose opposing feedback of at least 98.1 N and back-calculate I. Add bias and clip total at ±600 N. Saturation can exhaust braking margin. Acceleration is a trajectory setting. Evidence covers known 0–10 kg trials, without qualifying the manual's 50 kg payload.

**G** — RP03–04 retained native position control, equality and pad settings. E passive settings improved fixed-task slip from 7.768/9.771/6.609 to 2.963/2.643/0.974 mm, with tracking lag rising from 0.0295 to 0.1044 rad. Pad substitution passed 1/3. Equality substitution passed 3/3 without clear advantage. The external SV controller switches on filtered proxy ≥1 N or first fingertip ≥0.5 N for a 20 N request. It sets actuator gain to one and cancels position feedback while retaining the velocity bias term. The effort command therefore differs from delivered actuator torque. The force update uses the previous sample and commands a negative rate when raw proxy exceeds min(230 N, 1.15 × target). RMQ joint-regression.jsonl reports 20 N request peaking at 23.877 N and 235 N derated to 220 N peaking at 231.48 N. The 230 N guard reacts after measurement. Readiness requires both fingertips on each object and filtered error within max(2 N, 5% of target) for 100 consecutive ticks. Hold evaluation instead uses mean error within max(2 N, 10% of target). Loss, timeout and release have separate paths. Normal force proxy, actuator torque and hardware grip force are different quantities.

**P** — PC QUALIFICATION PC05 and RP05. [EBiM Task3 camera views](https://github.com/EBiM-Benchmark/benchmark/blob/161db49e9eafd34be31e5bdada72d8e2f796c16a/task3_mujoco/config.json#L207-L215) give optional three-view rendering at 640×480 and 20 Hz with enabled=false. That source alone cannot establish dataset timing. Applying the cadence to 8 RGB and 7 depth images is a project decision. The archived dataset attribution requires separate evidence. 30 Hz references [Franka vision-kit defaults](https://github.com/frankarobotics/franka_ros2/blob/e3dc9aca67ec0a8e0150bebe20ad6cbcf98fe50c/franka_description_extensions/franka_vision_and_manipulation_kit/config/default_config.yaml), including ZED grab and publish rates. That ZED profile disables depth. Simulated depth and all-stream scheduling are project decisions. Scale fy by 480/native height, use fx=fy and center (320,240). This preserves vertical FOV and may crop horizontal coverage. Depth is optical Z. Registered depth needs target visibility. Direct target-camera depth is synthetic. Reject out-of-range or nonfinite samples before and after noise with NaN. RealSense ideal ranges inform project validity filters. ZED range is a study assumption. LiDAR uses local XY from +X toward +Y with symmetric endpoints. Device scan origin is unresolved. IMU reports specific force and angular velocity. External generalized effort can include contact and applied loads. No hardware observer is supplied.

**N** — independent synthetic noise settings from the nominal simulation configuration. No sensor-specific empirical calibration or temporal correlation model.

**R** — SV operating-rate decision and RMQ AUDITED_RESULTS.json on the study host. OSMesa 3 workers, 0.5 Hz, 300 simulated seconds in 229.455 wall seconds, 151 batches including t=0. EGL 1 worker, 1 Hz, 24 simulated seconds. The separate 20/30 Hz offline trials lasted only two simulated seconds each. Neither backend establishes hard realtime. The finite test fixture uses integer rates and latest-value delivery. It cannot reproduce the external fractional-rate pipeline.

## Mapping the 198 modified fields

* 28 armature changes across two arms and two variants use E. The 56 actuator arrays use E with the project mapping gainprm[0]=kp, biasprm[1:3]=[−kp,−kv]. The zero-velocity feedforward depends on the new gain.
* 36 passive changes on 12 Vision Kit gripper joints use E and the G comparison. Mimic constraints and pad contacts retain B.
* 74 intrinsic changes use P. Four D455 near filters move from 0.4 to 0.6 m. The other native raster fields retain B. Keyframe controls are derived separately from bias forces and are outside the delta count.

The authority check (test/test_sv_authority.py) in a source checkout verifies the table values and model bindings. Keep docs alongside config when running this check on a relocated package.

## RMQ qualification overlay

Use the table below for the historical SV selection. For the revised **test policy only**, the following rules take precedence over the corresponding SV entries. The original ledger bytes remain available to reproduce the comparison. No XML control mode or application default changes. All force values below are engine proxies.

* **Lift startup** — use q(t) = 0.05 (1 − cos(π min(t,1))) m from rest for the 100 mm probe, then settle for 0.5 s. Peak reference acceleration is 0.4935 m/s², below the 0.6 trajectory setting. Require zero clipping during smooth startup. Retain the immediate step as a stress input. Count exact clipping from pre-limit demand and separately count time at or above 599.4 N. For each 2 s motion interval or 2.5 s disturbance interval the latter fraction must be ≤5%. Peak error ≤20 mm, speed ≤0.33 m/s, disturbance final error ≤5 mm. Known mass additions are 0 and 10 kg. The separate 5/10 kg-equivalent force steps do not change inertia. No guarantee for a heavier payload or sustained saturation.
* **Free tracking** — for the unloaded reference 0.1(1−cos(πt/2)) rad, allocate (6×0.1 + (6×1+3)×0.1π/2)/40 = 0.05034 rad. The six nominal unit-ratio links contribute dry and viscous friction, the servo adds damping. This project screening budget neglects acceleration and contact. It gives no physical jaw calibration.
* **Effort entry** — let T = min(request,220) N. Limit transferred actuator torque to min(legacy cap,1.5 T/20) Nm. This extends the 20 N handoff ratio and avoids transferring all approach torque at first contact. Retain the existing velocity bias. For the integrator use min(T,230/1.10) N, reserving the existing 10% hold band below 230 N. This makes the highest internal setpoint 209.09 N. Readiness and mean-force tests still compare against T, including T=220 N. The readiness lower edge is 209 N there, so the nominal margin is small. No claim for untested objects.
* **Peak and hold** — for 20 N keep the existing 25 N ceiling. For other tested requests require peak ≤ min(230,1.15 T) N across both grippers. This stricter project screen measures crossings independently of the reactive guard. Require ≥99% two-tip contact during lift, hold, carry and stop, ≤10 mm slip, ≥80 mm lift, ≥200 mm carry and final XY/Z errors ≤15/3 mm. Hold means use the final 500 ms. The historical label natural denotes an injected 100 N downward pull, not spontaneous slip. The other cases disable collisions, pull during carry or remove contact before closure.

Run the checkout tests with ordinary Python under the locked environment from the repository root. The CMake native option includes motion and grip. The five-minute Linux throughput check is host-sensitive and runs separately.

~~~sh
uv sync --locked
export MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=4
uv run --locked python test/test_rmq_motion.py
uv run --locked python test/test_rmq_grip.py
uv run --locked python test/test_rmq_stability.py "$(mktemp -d)"
~~~

Use the grip script with --archived for the old controller and the same strict peak screen. Its expected nonzero exit records the failed historical cases. The throughput test replays the historical step startup for comparison. It requires 151 batches including tick zero, all 138 fields, no simulation warnings, clean worker exits, RTF ≥1.10 and P95 ≤2 s. It evaluates synthetic observations on the tested host.

## Selected parameter index

Each key joins to the ledger for original wording, test anchor and limitations. Source keys above distinguish selection from numerical coincidence. Quoted JSON strings are retained for exact comparison.

| Parameter | Value | Unit | Source key | Meaning |
|---|---|---|---|---|
| fr3.armature | 0.1 | kg*m^2 | E | reflected additional joint-coordinate inertia |
| fr3.damping | 0.003 | Nm*s/rad | B + E | passive viscous torque |
| fr3.frictionloss | 0.2 | Nm | B + E | joint dry friction |
| spine.armature | 0 | kg | B | extra translational inertia |
| spine.position_gain | 12 | 1/s | S | reference simulation controller |
| spine.velocity_gain | 800 | N*s/m | S | reference simulation controller |
| spine.feedback_limit | 200 | N | S | reference simulation controller |
| spine.total_limit | 600 | N | S | reference simulation controller |
| spine.speed | 0.3 | m/s | S | reference simulation controller |
| spine.acceleration | 0.6 | m/s^2 | S | reference trajectory test setting, not limiter in unified.py |
| tmr.steer.damping | 20 | Nm*s/rad | T | wheel mechanical/contact parameter |
| tmr.drive.damping | 5 | Nm*s/rad | T | wheel mechanical/contact parameter |
| tmr.steer.frictionloss | 5 | Nm | T | wheel mechanical/contact parameter |
| tmr.drive.frictionloss | 1 | Nm | T | wheel mechanical/contact parameter |
| tmr.caster.damping | 0.003 | Nm*s/rad | T | wheel mechanical/contact parameter |
| tmr.rocker.damping | 0.003 | Nm*s/rad | T | wheel mechanical/contact parameter |
| tmr.wheel.friction | 1 .005 .0001 | mixed friction units | T | wheel mechanical/contact parameter |
| tmr.wheel.condim | 4 | count | T | wheel mechanical/contact parameter |
| gripper.armature | 0.01 | kg*m^2 | E | all 6 moving knuckle/tip joints per gripper |
| gripper.damping | 1 | Nm*s/rad | E | all 6 moving knuckle/tip joints per gripper |
| gripper.frictionloss | 0.1 | Nm | E | all 6 moving knuckle/tip joints per gripper |
| gripper.kp | 40 | Nm/rad | B + G | nominal gripper/contact parameter |
| gripper.kv | 3 | Nm*s/rad | B + G | nominal gripper/contact parameter |
| gripper.actuator_force_cap | 50 | Nm | B + G | nominal gripper/contact parameter |
| gripper.eq.solref | .003 1 | solver | B + G | nominal gripper/contact parameter |
| gripper.eq.solimp | .95 .99 .001 .5 2 | solver | B + G | nominal gripper/contact parameter |
| gripper.tip.friction | .7 .005 .0001 | mixed friction units | B + G | nominal gripper/contact parameter |
| gripper.tip.condim | 4 | count | B + G | nominal gripper/contact parameter |
| gripper.tip.solref | .02 1 | solver | B + G | nominal gripper/contact parameter |
| gripper.tip.solimp | .99 .995 .001 .5 2 | solver | B + G | nominal gripper/contact parameter |
| camera.width | 640 | px | P | nominal simulation observation |
| camera.height | 480 | px | P | nominal simulation observation |
| D455.range | .6 6 | m | P | nominal simulation observation |
| D405.range | .07 .5 | m | P | nominal simulation observation |
| ZED.range | .1 10 | m | P | nominal simulation observation |
| D455.depth_noise | 0.01 | m | N | nominal simulation observation |
| D405.depth_noise | 0.005 | m | N | nominal simulation observation |
| ZED.depth_noise | 0.01 | m | N | nominal simulation observation |
| lidar.rate | 30 | Hz | P | nominal simulation observation |
| lidar.fov | 275 | deg | P | nominal simulation observation |
| lidar.rays | 1651 | count | P | nominal simulation observation |
| lidar.range | .05 40 | m | P | nominal simulation observation |
| lidar.noise | 0.02 | m | N | nominal simulation observation |
| imu.rate | 100 | Hz | P | nominal simulation observation |
| imu.accel_noise | 0.05 | m/s^2 | N | nominal simulation observation |
| imu.gyro_noise | 0.01 | rad/s | N | nominal simulation observation |
| candidate.B.arm.J1.kp | 6000 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J1.kv | 180 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J2.kp | 6000 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J2.kv | 180 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J3.kp | 5000 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J3.kv | 160 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J4.kp | 5000 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J4.kv | 160 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J5.kp | 1800 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J5.kv | 70 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J6.kp | 1400 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J6.kv | 60 | Nm*s/rad | E | joint velocity damping |
| candidate.B.arm.J7.kp | 1000 | Nm/rad | E | joint position servo stiffness |
| candidate.B.arm.J7.kv | 50 | Nm*s/rad | E | joint velocity damping |
| physics.timestep | 0.001 | s | B | integration step |
| physics.integrator | implicitfast | enum | B | integrator |
| physics.cone | pyramidal | enum | B | global friction cone |
| physics.iterations | 80 | count | B | solver iteration cap |
| fr3.torque_limit | 87 87 87 87 12 12 12 | Nm | B | symmetric actuator caps |
| spine.stroke | 0..0.827 | m | S | nominal bounded lift control |
| spine.integral_gain | 4000 | N/m | S | nominal bounded lift control |
| spine.integral_limit | 150 | N | S | nominal bounded lift control |
| spine.speed_guard | 0.32 | m/s | S | nominal bounded lift control |
| spine.brake_reserve | 98.1 | N | S | nominal bounded lift control |
| tmr.steer.position_to_speed_gain | 8 | 1/s | K | wheel-state feedback and actuator adaptation |
| tmr.steer.velocity_gain | 12 | Nm*s/rad | K | wheel-state feedback and actuator adaptation |
| tmr.steer.reference_speed_limit | 6 | rad/s | K | wheel-state feedback and actuator adaptation |
| tmr.drive.velocity_gain | 8 | Nm*s/rad | K | wheel-state feedback and actuator adaptation |
| tmr.feedback_gain | 2 | 1/s | K | wheel-state feedback and actuator adaptation |
| tmr.feedback_limit_xy | 0.1 | m/s | K | wheel-state feedback and actuator adaptation |
| tmr.feedback_limit_yaw | 0.15 | rad/s | K | wheel-state feedback and actuator adaptation |
| tmr.direction_margin | 0.15 | rad | K | Stateless direction threshold offset |
| tmr.wheel_velocity_limit | 20 | rad/s | K | test acceptance cap, not applied wheel command limiter |
| tmr.actuator_limit | 500 | Nm | K | wheel-state feedback and actuator adaptation |
| tmr.zero_command | reset pose debt; zero twist | semantic | K | wheel-state feedback and actuator adaptation |
| gripper.request_force_range | 20..235 | N proxy | G | position approach then bounded contact effort |
| gripper.internal_force_cap | 220 | N proxy | G | position approach then bounded contact effort |
| gripper.high_force_guard | 230 | N proxy | G | Reactive proxy threshold |
| gripper.force_integral_gain | 0.25 | Nm/(N*s) | G | position approach then bounded contact effort |
| gripper.effort_rate_limit | 50 | Nm/s | G | position approach then bounded contact effort |
| gripper.ready_window | 100 | ms | G | position approach then bounded contact effort |
| gripper.loss_window | 30 | ms | G | position approach then bounded contact effort |
| gripper.effort_endpoint_guard | 0.79 | rad | G | position approach then bounded contact effort |
| gripper.aperture_map | 161 points, 0..0.8 rad | table | G | position approach then bounded contact effort |
| gripper.aperture_speed_test | 20,60 | mm/s | G | position approach then bounded contact effort |
| gripper.low_force.approach_rate | 0.12 | rad/s | G | position approach then bounded contact effort |
| gripper.low_force.first_contact | 0.5 | N | G | position approach then bounded contact effort |
| gripper.low_force.initial_effort_cap | 1.5 | Nm | G | position approach then bounded contact effort |
| gripper.low_force.proportional_gain | 0.04 | Nm/N | G | position approach then bounded contact effort |
| gripper.low_force.raw_excess_gain | 0.03 | Nm/N | G | position approach then bounded contact effort |
| gripper.low_force.lower_duration | 4 | s | G | position approach then bounded contact effort |
| gripper.readiness_timeout | 8 | s | G | close deadline for all force branches |
| startup.contract | reference keyframe + initialize ctrl targets + controller before step | semantic | B | supported startup |
| camera.capture_reference_rate | 30 | Hz | P | hardware-referenced nominal capture target |
| camera.observation_rate | 20 | Hz | P | Project cadence for 15 streams |
| camera.full_native_streams | 15 | count | P | 8 RGB + 7 depth |
| robot.state_rate | 500 | Hz | P | nominal simulated state rate |
| camera.depth_registered | optional; source project + target visibility check; invalid NaN | semantic | P | registered source observation with visibility oracle |
| camera.depth_rgb_frame | optional synthetic direct RGB-frame depth | semantic | P | virtual camera optical-z |
| external_torque.contract | ground_truth = applied wrench + external contact; direct generalized separately; estimate unavailable | semantic | P | explicit simulator truth |
| lidar.scan_sector | local +X; -137.5..137.5 | deg | P | sensor local scan |
| runtime.full_cpu_realtime | 20/30Hz full simultaneous native image delivery not achieved; lower measured rate boundary; see OPERATING_RATE_DECISION.json | status | R | delivery wall-time RTF |
| gripper.normal.approach_rate | 0.4 | rad/s | G | non-low-force position approach |
| gripper.low_force.branch_max | 20 | N proxy | G | low-force branch applies at or below 20 |
| gripper.contact.filter_alpha | 0.05 | 1/step | G | first-order contact proxy filter at 1ms |
| gripper.contact.switch_filtered_N | 1 | N proxy | G | normal torque-mode transition threshold |
| gripper.guard.relative_factor | 1.15 | ratio | G | minimum of absolute 230 and relative guard; mitigation not hard contact-force guarantee |
| gripper.ready.error_abs | 2 | N proxy | G | minimum absolute readiness tolerance |
| gripper.ready.error_relative | 0.05 | ratio | G | relative readiness tolerance |
| gripper.normal.initial_effort_cap | 50 | Nm | G | normal switch initial torque cap |
| gripper.position.close_limit | 0.8 | rad | G | position approach cap |
| gripper.normal.lower_duration | 2 | s | G | selected test task trajectory duration |
| gripper.release.position_mode | "restore gain/bias/control range" | semantic | G | restore original position actuator map after force mode |
| gripper.proxy.definition | "mean of summed positive normal contact forces on two fingertip bodies; zero unless both tips contact target" | semantic | G | simulator contact proxy; not hardware force signal |
| gripper.abort.policy | "stop base; hold spine target at measured position; zero effort command; no subsequent planned carry/release" | semantic | G | contact-loss recovery; residual damping torque possible |
| gripper.ready.timeout_policy | "open target; hold spine; no lift" | semantic | G | empty-target recovery |
| gripper.force_mode.effort_range | [0, 50] | Nm | G | bounded effort command, actuator damping remains |
| gripper.force_mode.gain | 1 | 1 | G | force-mode gainprm0; affine position bias term zero |
| gripper.force_mode.ctrlrange | [-50, 50] | Nm | G | force-mode ctrlrange |
| spine.damping | 0 | N*s/m | B | nominal prismatic viscous damping |
| spine.frictionloss | 0 | N | B | nominal prismatic dry friction |
| tmr.selected_mode | "feedback" | semantic | K | projected traction, measured-angle direction selection, integrated command pose and wheel odometry |
| runtime.physics_step | 0.001 | s | B | controller and simulator step |
| runtime.sensor_rng_seed | 37 | integer | P | deterministic independent test stream generator, not hardware |
| camera.output_invalid | "NaN" | semantic | P | before and after additive nominal noise range filter |
| camera.output_geometry | "render native full visual at VGA, fixed vertical FOV; horizontal FOV changes with aspect ratio" | semantic | P | separate effective raster intrinsics from compiled camera declaration |
| runtime.full_sensor.profile | "SV_NATIVE_FULL" | semantic | R | 15 native VGA streams, state500 IMU100 LiDAR30 |
| runtime.full_sensor.osmesa.confirmed_rate | 0.5 | Hz | R | osmesa full 15-stream VGA lossless throughput operating rate |
| runtime.full_sensor.egl.confirmed_rate | 1.0 | Hz | R | egl full 15-stream VGA lossless throughput operating rate |
