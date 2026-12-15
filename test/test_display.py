#!/usr/bin/env python3
"""Smoke-test the installed ROS display launch in a virtual X11 session."""

import argparse
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def run_variant(variant, env, publish_joint_states=True):
    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen(
            [
                "xvfb-run",
                "-a",
                "ros2",
                "launch",
                "mfr3duo_description",
                "display.launch.py",
                f"configuration:={variant}",
                "gui:=false",
                "rviz:=true",
                f"publish_joint_states:={str(publish_joint_states).lower()}",
            ],
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 45
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError("display launch terminated")
                nodes = subprocess.run(
                    ["ros2", "node", "list", "--no-daemon", "--spin-time", "1"],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=10,
                )
                names = set(nodes.stdout.splitlines())
                log.seek(0)
                output = log.read()
                expected = {"/robot_state_publisher", "/rviz"}
                if publish_joint_states:
                    expected.add("/joint_state_publisher")
                if expected <= names and "OpenGl version" in output:
                    time.sleep(2)
                    log.seek(0)
                    output = log.read()
                    failures = (
                        "Error retrieving file",
                        "Could not load resource",
                        "Failed to load mesh",
                        "process has died",
                        "[ERROR]",
                    )
                    if not publish_joint_states and (
                        "/joint_state_publisher" in names
                        or "/joint_state_publisher_gui" in names
                        or "joint_state_publisher]: process started" in output
                        or "joint_state_publisher_gui]: process started" in output
                    ):
                        raise RuntimeError("unexpected local joint-state publisher")
                    if any(marker in output for marker in failures):
                        raise RuntimeError("RViz or launch reported an error")
                    if process.poll() is not None:
                        raise RuntimeError("display launch terminated")
                    print(
                        f"PASS: {variant} installed display (local states={publish_joint_states}) and RViz OpenGL startup",
                        flush=True,
                    )
                    return
            raise RuntimeError("display launch did not become ready")
        except Exception:
            log.seek(0)
            print(log.read(), flush=True)
            raise
        finally:
            stop(process)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package-root", type=Path, required=True)
    args = parser.parse_args()
    actual = Path(get_package_share_directory("mfr3duo_description")).resolve()
    if actual != args.package_root.resolve():
        raise RuntimeError(f"wrong installed package: {actual}")
    env = dict(
        os.environ,
        ROS_DOMAIN_ID=str(100 + os.getpid() % 100),
        ROS_LOCALHOST_ONLY="1",
        LIBGL_ALWAYS_SOFTWARE="1",
        QT_X11_NO_MITSHM="1",
    )
    for variant in ("base", "vision_kit"):
        run_variant(variant, env)
    run_variant("vision_kit", env, publish_joint_states=False)


if __name__ == "__main__":
    main()
