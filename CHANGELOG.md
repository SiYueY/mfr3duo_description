# Changelog

## 2.0.0 — Unreleased

- Rebuilt the nominal Mobile FR3 Duo v0.2 model from pinned upstream resources.
- Standalone Base, Vision Kit and Franka Hand URDF/Xacro and native MJCF models.
- Explicit physical, sensor and reference-state contracts; CPU reference consumer.
- Source provenance, reproducible mesh checks, regression and release documentation.
- Reject incompatible sensor profiles and non-1 ms reference-consumer models;
  bound camera-worker waits and distinguish physical and delivered throughput.

- Unified component-organized mesh tree and schema-2 asset manifest.
  Mesh paths and manifest structure changed; robot/joint/sensor names and
  model entry points are unchanged.
- Shared native XML fragments across configurations; strengthened direct
  mechanical contract, asset reproduction and installed-display checks.

This is not a hardware-certified model. See docs/compatibility.md.
