"""Optional local MuJoCo viewer and in-RAM pose recorder."""

from __future__ import annotations

import ctypes as ct
import time

import mujoco as mj
import numpy as np

from ..rollouts.walk import Sim


class Recorded(Sim):
    """Observe the arena after its own reset, without a second rollout."""

    preview = None

    def run(self, *args, **kwargs):
        run = super().run
        if self.preview is None:
            self.latest = run(*args, **kwargs)
        else:
            self.latest, poses = capture(self, lambda: run(*args, **kwargs))
            self.preview.append(poses)
        return self.latest


def capture(sim, rollout):
    original = sim.v.mj_step
    original.argtypes = [ct.c_void_p, ct.c_void_p]
    original.restype = None
    poses = [sim.d.qpos.copy()]
    ticks = int(sim.c.ticks)
    i = 0

    @ct.CFUNCTYPE(None, ct.c_void_p, ct.c_void_p)
    def step(model, data):
        nonlocal i
        original(model, data)
        i += 1
        if i % ticks == 0:
            poses.append(sim.d.qpos.copy())

    sim.v.mj_step = step
    try:
        y = rollout()
    finally:
        sim.v.mj_step = original
    q = np.array(poses)
    if not np.array_equal(q[1:, :7], y[:, :7]):
        raise RuntimeError("Preview frames did not match the simulated trajectory")
    return y, q


def decorate(model, name):
    """Cosmetic only, applied to the viewer model after scoring."""
    if name.startswith("kick_"):
        model.geom("ball_geom").rgba[:] = (1.0, 0.37, 0.08, 1.0)


def frame(camera, poses, name, i, initialize=False):
    kick = name.startswith("kick_")
    rise = name.startswith("rise_")
    if initialize:
        camera.azimuth = 127.0
        if kick:
            camera.azimuth = 106.0 if name == "kick_right" else -106.0
        elif name in ("roulade", "ground_pick", "sitstand", "from_seated"):
            camera.azimuth = 105.0
        elif rise:
            camera.azimuth = -126.0 if name == "rise_left" else 126.0
        camera.elevation = -17.0 if not kick else -23.0
        camera.distance = 0.60 if rise else (0.65 if name == "roulade" else 0.56)
    xy = poses[i, :2]
    if kick:
        ball = poses[i, 35:37]
        xy = 0.5 * (ball + xy)
        camera.distance = 0.56 + 0.90 * max(0.0, np.linalg.norm(ball - poses[i, :2]) - 0.11)
    elif name not in ("short", "long", "cycle", "stand"):
        xy = poses[max(0, i - 10) : i + 11, :2].mean(0)
    camera.lookat[:] = [*xy, 0.108 if rise or name == "roulade" else 0.125]


def set_pose(model, data, poses, i):
    data.qpos[:] = poses[i]
    data.time = i * 0.02
    mj.mj_forward(model, data)


def play(model, poses, name, rate=1.0):
    import mujoco.viewer as viewer

    decorate(model, name)
    data = mj.MjData(model)
    set_pose(model, data, poses, 0)
    with viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False) as window:
        with window.lock():
            window.opt.geomgroup[3] = 0
            frame(window.cam, poses, name, 0, True)
        start = time.monotonic()
        while window.is_running():
            i = int((time.monotonic() - start) * 50 * rate) % (len(poses) + 50)
            i = min(i, len(poses) - 1)
            with window.lock():
                set_pose(model, data, poses, i)
                frame(window.cam, poses, name, i)
            window.set_texts((None, None, name, f"{i * 0.02:.2f} s   {rate:g}x"))
            window.sync()
            time.sleep(0.01)
