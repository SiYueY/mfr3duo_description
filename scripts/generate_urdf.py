#!/usr/bin/env python3
"""Generate the three static URDFs from the single canonical Xacro entry."""

import argparse
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

CONFIGURATIONS = ("base", "vision_kit", "franka_hand")
HEADER = '<?xml version="1.0" encoding="UTF-8"?>\n<!-- Generated from mfr3duo.urdf.xacro; do not edit. -->\n'


def expand(root, configuration, env):
    run = subprocess.run(
        [
            "xacro",
            str(root / "urdf/mfr3duo.urdf.xacro"),
            f"configuration:={configuration}",
        ],
        env=env,
        check=True,
        stdout=subprocess.PIPE,
        text=True,
    )
    robot = ET.fromstring(run.stdout)
    ET.indent(robot, space="  ")
    return (HEADER + ET.tostring(robot, encoding="unicode") + "\n").encode()


def generate(root, check=False):
    root = root.resolve()
    with tempfile.TemporaryDirectory(prefix="mfr3duo-generate-") as tmp:
        share = Path(tmp) / "share"
        index = share / "ament_index/resource_index/packages"
        index.mkdir(parents=True)
        (index / "mfr3duo_description").touch()
        (share / "mfr3duo_description").symlink_to(root, target_is_directory=True)
        env = os.environ.copy()
        env["AMENT_PREFIX_PATH"] = tmp
        for key in ("ROS_PACKAGE_PATH", "COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH"):
            env.pop(key, None)
        for configuration in CONFIGURATIONS:
            path = root / "urdf" / f"mfr3duo_{configuration}.urdf"
            data = expand(root, configuration, env)
            if check:
                if not path.is_file() or path.read_bytes() != data:
                    raise RuntimeError(f"Generated URDF differs: {path}")
            else:
                path.write_bytes(data)
            print(f"{configuration}: {'verified' if check else 'generated'}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--package-root", type=Path, default=Path(__file__).resolve().parents[1]
    )
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    generate(args.package_root, args.check)
