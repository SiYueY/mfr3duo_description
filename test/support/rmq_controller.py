"""Finite RMQ feedback policy. See docs/simulation-parameters.md for provenance."""

import math

import mujoco as m
import numpy as np

from .mjcf_fixture import Robot


class FeedbackRobot(Robot):
    def __init__(self, a, load=0):
        if load:
            b = a.body("franka_spine_mounting_point").id
            a.body_mass[b] += load
            a.body_inertia[b] += load * 0.1**2 / 6
            m.mj_setConst(a, m.MjData(a))
        super().__init__(a)
        self.last_target = self.target[self.spine]
        self.integral = 0.0
        self.target[self.spine] = 0.1
        self.effort = {}
        self.cmd = np.zeros(3)
        self.angles = np.zeros(2)
        self.speeds = np.zeros(2)
        self.odom = np.zeros(3)
        self.ref_pose = np.zeros(3)
        self.max_steer = self.max_drive = 0.0
        self.raw_force = 0.0

    def inverse(self):
        """Two-wheel reference, matching Franka's unwrapped previous-angle decision."""
        vx, vy, yaw = self.cmd
        for k, (_, _, x, y, radius) in enumerate(self.wheel_geometry):
            dx, dy = vx - y * yaw, vy + x * yaw
            speed = math.sqrt(dx * dx + dy * dy) / radius
            if speed > 1e-3:
                angle = math.atan2(dy, dx)
                if abs(angle - self.angles[k]) > math.pi / 2:
                    angle = math.atan2(-dy, -dx)
                    speed = -speed
                self.angles[k] = angle
            self.speeds[k] = speed

    def forward(self):
        vx = vy = w = norm = 0.0
        for si, di, x, y, radius in self.wheel_geometry:
            angle = self.data.qpos[self.qids[si]]
            speed = self.data.qvel[self.vids[di]] * radius
            dx, dy = speed * math.cos(angle), speed * math.sin(angle)
            vx += dx
            vy += dy
            w += dy * x - dx * y
            norm += x * x + y * y
        return vx / 2, vy / 2, w / norm

    def step(self, velocity=(0, 0, 0)):
        desired = np.asarray(velocity, float)
        if (
            desired.shape != (3,)
            or not np.isfinite(desired).all()
            or not np.isfinite(self.target).all()
        ):
            raise ValueError("invalid command")
        a, d = self.model, self.data
        t = self.target
        for i, g in zip(self.arm, self.arm_gains):
            d.ctrl[i] = t[i] + d.qfrc_bias[self.vids[i]] / g
        i = self.spine
        vr = np.clip((t[i] - self.last_target) / 0.001, -0.3, 0.3)
        self.last_target = t[i]
        vc = np.clip(vr + 12 * (t[i] - d.qpos[self.qids[i]]), -0.3, 0.3)
        ev = vc - d.qvel[self.vids[i]]
        if abs(800 * ev + self.integral) < 200:
            self.integral = float(np.clip(self.integral + 4000 * ev * 0.001, -150, 150))
        fb = float(np.clip(800 * ev + self.integral, -200, 200))
        measured = d.qvel[self.vids[i]]
        if measured >= 0.32:
            fb = min(fb, -98.1)
            self.integral = float(np.clip(fb - 800 * ev, -150, 150))
        elif measured <= -0.32:
            fb = max(fb, 98.1)
            self.integral = float(np.clip(fb - 800 * ev, -150, 150))
        self.raw_force = d.qfrc_bias[self.vids[i]] + fb
        d.ctrl[i] = np.clip(self.raw_force, -600, 600)
        for i in self.grip:
            d.ctrl[i] = self.effort.get(i, t[i])
        c, s = np.cos(self.ref_pose[2]), np.sin(self.ref_pose[2])
        self.ref_pose += 0.001 * np.array(
            [
                c * desired[0] - s * desired[1],
                s * desired[0] + c * desired[1],
                desired[2],
            ]
        )
        error = self.ref_pose - self.odom
        c, s = np.cos(self.odom[2]), np.sin(self.odom[2])
        correction = np.array(
            [c * error[0] + s * error[1], -s * error[0] + c * error[1], error[2]]
        )
        self.cmd = desired + np.clip(
            2 * correction, [-0.10, -0.10, -0.15], [0.10, 0.10, 0.15]
        )
        if not np.any(desired):
            self.ref_pose[:] = self.odom
            self.cmd[:] = 0.0
        self.inverse()
        for k, (si, di, x, y, radius) in enumerate(self.wheel_geometry):
            err = math.atan2(
                math.sin(self.angles[k] - d.qpos[self.qids[si]]),
                math.cos(self.angles[k] - d.qpos[self.qids[si]]),
            )
            direction = 1.0
            if abs(err) > math.pi / 2 + 0.15:
                err = math.atan2(math.sin(err + math.pi), math.cos(err + math.pi))
                direction = -1.0
            sv = np.clip(8 * err, -6, 6)
            d.ctrl[si] = np.clip(
                12 * (sv - d.qvel[self.vids[si]])
                + a.dof_damping[self.vids[si]] * sv
                + a.dof_frictionloss[self.vids[si]] * np.sign(sv),
                *a.actuator_ctrlrange[si],
            )
            ref = direction * self.speeds[k] * max(0, math.cos(err))
            d.ctrl[di] = np.clip(
                8 * (ref - d.qvel[self.vids[di]])
                + a.dof_damping[self.vids[di]] * ref
                + a.dof_frictionloss[self.vids[di]] * np.sign(ref),
                *a.actuator_ctrlrange[di],
            )
        m.mj_step(a, d)
        self.max_steer = max(
            self.max_steer,
            max(abs(d.qvel[self.vids[si]]) for si, _, *rest in self.wheel_geometry),
        )
        self.max_drive = max(
            self.max_drive,
            max(abs(d.qvel[self.vids[di]]) for _, di, *rest in self.wheel_geometry),
        )
        vx, vy, w = self.forward()
        c, s = np.cos(self.odom[2]), np.sin(self.odom[2])
        self.odom += 0.001 * np.array([c * vx - s * vy, s * vx + c * vy, w])
