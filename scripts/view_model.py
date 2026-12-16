#!/usr/bin/env python3
"""Start the native viewer from the supported reference keyframe."""

import argparse
import threading
import time
from pathlib import Path

import mujoco as mj
import numpy as np


def initialized_model(path):
    if mj.__version__ != "3.17.0":
        raise RuntimeError("requires MuJoCo 3.17.0")
    model = mj.MjModel.from_xml_path(str(path))
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key("reference").id)
    mj.mj_forward(model, data)
    for j in range(model.njnt):
        if model.jnt_limited[j]:
            lo, hi = model.jnt_range[j]
            if not lo - 1e-12 <= data.qpos[model.jnt_qposadr[j]] <= hi + 1e-12:
                raise ValueError(f"illegal reference joint: {model.joint(j).name}")
    if not np.isfinite(data.qpos).all() or not np.isfinite(data.ctrl).all():
        raise ValueError("nonfinite reference")
    return model, data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--variant", choices=("base", "vision_kit"), default="vision_kit")
    p.add_argument(
        "--package-root", type=Path, default=Path(__file__).resolve().parents[1]
    )
    mode = p.add_mutually_exclusive_group()
    mode.add_argument(
        "--check", action="store_true", help="validate initialization without GUI"
    )
    mode.add_argument(
        "--smoke",
        action="store_true",
        help="open and close native viewer for qualification",
    )
    args = p.parse_args()
    model, data = initialized_model(
        args.package_root / "mjcf" / f"scene_{args.variant}.xml"
    )
    if args.check:
        print(f"PASS: {args.variant}: initialized reference")
        return
    import mujoco.viewer

    if args.smoke:
        # launch_passive starts a daemon render thread; close requests exit
        # but does not join it. Keep model/data alive until GLFW cleanup ends.
        existing_threads = set(threading.enumerate())
        with mujoco.viewer.launch_passive(model, data) as viewer:
            for _ in range(100):
                if not viewer.is_running():
                    raise RuntimeError("viewer stopped unexpectedly")
                with viewer.lock():
                    mj.mj_step(model, data)
                viewer.sync()
                time.sleep(0.002)
            if sum(w.number for w in data.warning) or not np.isfinite(data.qpos).all():
                raise RuntimeError("unexpected simulator warning or nonfinite state")
        deadline = time.monotonic() + 30.0
        for thread in set(threading.enumerate()) - existing_threads:
            thread.join(timeout=max(0.0, deadline - time.monotonic()))
            if thread.is_alive():
                raise RuntimeError("native viewer thread did not terminate")
        print(f"PASS: {args.variant}: native viewer lifecycle")
    else:
        # This is a viewer, not a gravity-compensated motion controller.
        mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
