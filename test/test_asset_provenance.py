#!/usr/bin/env python3
"""Reject corrupt source identities even if delivered asset bytes are intact."""

import argparse
import copy
import json
import sys
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
root = p.parse_args().package_root.resolve()
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from verify_assets import verify

doc = json.loads((root / "ASSET_MANIFEST.json").read_text())
name = next(n for n, e in doc["files"].items() if not e["modified"])
derived = next(n for n, e in doc["files"].items() if "derived_from" in e)
shared = next(
    n
    for n, e in doc["files"].items()
    if n != name
    and e["upstream_license_path"] == doc["files"][name]["upstream_license_path"]
)
for n, k, v in [
    (shared, "license_file", "README.md"),
    (name, "commit", "z" * 40),
    (name, "upstream_sha256", "0" * 64),
    (name, "upstream_sha256", "1" * 64),
    (derived, "upstream_path", "wrong.obj"),
]:
    broken = copy.deepcopy(doc)
    broken["files"][n][k] = v
    try:
        verify(root, broken)
    except ValueError:
        pass
    else:
        raise AssertionError((n, k))
print("PASS: five provenance mutations rejected")
