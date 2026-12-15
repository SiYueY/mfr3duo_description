# Release policy

## 1. Branch and version policy

main is the maintained V2 source tree and default public entry point.
Historical development and pre-V2 assets are outside the V2 release
scope. Do not merge historical CAD or unreviewed assets into main.
Versions are identified by tags of the form vMAJOR.MINOR.PATCH.
The package and Python project versions must agree.

## 2. Required release checks

| Gate | Acceptance |
| :--- | :--- |
| Source and attribution | Resource mapping, hashes, notices and redistribution scope reviewed |
| Mechanical contract | URDF and native MJCF consistency and physical regressions pass |
| Reproducibility | Static URDF generation, derived mesh reproduction and uv lock pass |
| Deployment | Clean ROS/native environment, installed resource checks and RViz startup |
| CI | Both hosted jobs pass on the exact release commit |
| Endurance | Report physics, delivery and output throughput and dropped batches |

Publish only after maintainer review. A passing CI run is not legal
clearance, hardware certification or arbitrary manipulation qualification.
No research archives, private logs or unrelated historical assets
belong in a release artifact.

## 3. Artifact policy

A release consists of a tagged source snapshot, release notes and
checksums for any separately distributed artifacts. Preserve the
root LICENSE, NOTICE and asset manifest in all distributed resource
packages. Changes to a frozen model require the appropriate regressions.
