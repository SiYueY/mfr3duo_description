# Compatibility and limitations

## 1. Supported configurations

| Component | Qualified environment |
| :--- | :--- |
| URDF/Xacro and RViz | Ubuntu 22.04 amd64, ROS 2 Humble |
| Native model | MuJoCo 3.17.0 |
| Internal qualification consumer | Linux x86-64, Python 3.12.12, uv lockfile |
| CPU rendering | OSMesa, software OpenGL |

Other platforms or engine versions are not claimed qualified. ROS
uses its distribution Python; uv manages the separate native environment.

## 2. Qualified scope

The regression suite verifies source assets, cross-format kinematics
and inertia, basic physical motion, known-pose grasp fixtures,
reference runtime contracts, and real simulated sensor output. Independent
ROS build/install and headless RViz startup have positive evidence.
The tests do not qualify all robot tasks or hardware control.

## 3. Known limitations

| Area | Boundary |
| :--- | :--- |
| Hardware | Mass, actuator, contact and sensor assumptions are nominal |
| Gazebo Fortress | Historical basic motion and scoped ROS/MoveIt evidence; full application not qualified |
| Robotiq in Fortress | Installed physics backend lacks qualified mechanical coupling |
| CPU Gazebo perception | Software rendering performance is insufficient for full realtime perception |
| Native Full Sensor | Legacy low-rate diagnostic profile; no hard realtime guarantee |
| SV full VGA observation | 20/30 Hz lossless non-realtime intent; measured operating boundary OSMesa 0.5 Hz / EGL 1 Hz, not a guaranteed deadline |
| Native camera timeout | Blocked native OpenGL calls cannot safely be killed by Python; terminate consumer process before reuse |

The package does not ship hardware drivers, production controllers,
a MoveIt configuration, or a Gazebo integration runtime. Do not use
the nominal model for safety-critical control without independent
hardware validation.
