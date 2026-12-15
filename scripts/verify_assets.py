#!/usr/bin/env python3
"""Check declared imported/derived assets and source attribution."""
import argparse
import hashlib
import json
from pathlib import Path

def verify(root):
    root = root.resolve()
    entries = json.loads((root / "ASSET_MANIFEST.json").read_text())["files"]
    def local(name):
        p = (root / name).resolve()
        if not p.is_relative_to(root) or not p.is_file():
            raise ValueError(f"missing or external resource: {name}")
        return p
    def digest(name):
        return hashlib.sha256(local(name).read_bytes()).hexdigest()
    checked_notices = set()
    for name, entry in entries.items():
        if digest(name) != entry["sha256"]:
            raise ValueError(f"hash mismatch: {name}")
        license_path = local(entry["license_file"])
        original = entry["upstream_license_path"]
        key = (original, entry["upstream_license_sha256"])
        if key not in checked_notices:
            content = license_path.read_bytes()
            if license_path.name == "NOTICE":
                start = b"\n--- " + original.encode() + b" ---\n\n"
                if start not in content:
                    raise ValueError(f"missing original license: {original}")
                content = content.split(start, 1)[1].split(b"\n--- licenses/", 1)[0]
                # Each original is followed by exactly one framing newline.
                content = content[:-1]
            if hashlib.sha256(content).hexdigest() != key[1]:
                raise ValueError(f"license text mismatch: {original}")
            checked_notices.add(key)
        if len(entry["commit"]) != 40 or not entry["upstream_path"]:
            raise ValueError(f"missing upstream identity: {name}")
        if "derived_from" in entry:
            src = entries[entry["derived_from"]]
            if any(entry[k] != src[k] for k in ("license", "commit", "upstream_sha256")):
                raise ValueError(f"derived attribution mismatch: {name}")
    manifest = json.loads((root / "mjcf/mesh_sources.json").read_text())["source_meshes"]
    derived = set()
    for src, item in manifest.items():
        if digest(src) != item["source_sha256"]:
            raise ValueError(f"source hash mismatch: {src}")
        for part in item["parts"]:
            for obj in [part] + ([part["lod"]] if "lod" in part else []):
                name = obj["file"]
                if digest(name) != obj["sha256"] or entries[name]["derived_from"] != src:
                    raise ValueError(f"derived hash mismatch: {name}")
                derived.add(name)
    actual = {str(p.relative_to(root)) for p in (root / "mjcf/meshes").glob("*.obj")}
    if derived != actual:
        raise ValueError("unmapped derived meshes")
    original = {str(p.relative_to(root)) for p in (root / "meshes").rglob("*") if p.is_file()}
    if not original <= set(entries):
        raise ValueError("unmapped original mesh")
    print(f"PASS: {len(entries)} provenance entries, {len(original)} original meshes, {len(derived)} derived meshes")

if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--package-root", type=Path, default=Path(__file__).resolve().parents[1])
    verify(p.parse_args().package_root)
