# Contributing

Contributions are welcome. Use the supported environment and follow
the [developer guide](docs/maintenance.md) before opening a pull request.

## Changes

- Base contributions on main and keep changes focused.
- For mechanical changes, update both model formats and run equivalence
  and physical tests.
- For new or modified assets, record upstream commit, path, license and
  hashes; preserve required attribution in NOTICE.
- Keep model qualification helpers portable. Use uv for native Python dependencies
  and the ROS distribution interpreter for ROS tools.
- Include reproduction steps, test results and any changed limitations.

## Issues

Report the model configuration, exact commit, OS, engine version,
renderer, entry point and a minimal reproducer. Distinguish model
defects from simulator or hardware limitations.

Do not contribute proprietary assets, private logs or hardware calibration
data without permission. Project contributions use Apache-2.0;
third-party materials retain their original terms.
