# Changelog

## 2.0.0 — Unreleased

- Rebuilt the nominal Mobile FR3 Duo v0.2 model from pinned upstream resources.
- Standalone Base and Vision Kit URDF/Xacro and native MJCF models aligned to the two official release assemblies.
- Explicit physical, sensor and reference-state contracts; CPU qualification helper.
- Source provenance, reproducible mesh checks, regression and release documentation.
- Reject incompatible sensor profiles and non-1 ms reference-consumer models;
  bound camera-worker waits and distinguish physical and delivered throughput.

- Unified component-organized mesh tree and schema-2 asset manifest.
  Mesh paths and manifest structure changed; robot/joint/sensor names and
  the retained model entry points are unchanged.
- Shared native XML fragments across configurations; strengthened direct
  mechanical contract, asset reproduction and installed-display checks.

- Removed the standalone Franka Hand variant and its unused assets; retained historical evidence in Git.
- Moved the finite reference consumer from examples/ to test/support; no public runtime is shipped.
- Improved floor scene presentation without changing its physical contact contract.

- Normalized component and asset paths, internal assembly Xacro names and
  semantic MJCF mesh IDs. Updated qualification module names and references.
  Model interfaces and numerical parameters are unchanged; internal paths,
  macros and mesh IDs are not backward-compatible.

- Apply frozen SV nominal FR3 armature/servo parameters and Robotiq passive
  dynamics; preserve URDF hardware reference parameters and model geometry.
- Reference-initialized native viewer launcher, separate VGA effective sensor
  configuration, complete numerical authority and strengthened negative gates.

This is not a hardware-certified model. See docs/compatibility.md.
