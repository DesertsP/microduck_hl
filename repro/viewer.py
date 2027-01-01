"""Optional local preview. Captures only this run's qpos, in RAM."""
import ctypes as ct
import time

import mujoco as mj
import numpy as np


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


def play(model, poses):
    import mujoco.viewer as viewer

    data = mj.MjData(model)
    with viewer.launch_passive(model, data) as window:
        with window.lock():
            window.cam.azimuth = 125
            window.cam.elevation = -17
            window.cam.distance = 0.55
        start = time.monotonic()
        while window.is_running():
            i = int((time.monotonic() - start) * 50) % (len(poses) + 50)
            data.qpos[:] = poses[min(i, len(poses) - 1)]
            mj.mj_forward(model, data)
            with window.lock():
                window.cam.lookat[:] = [data.qpos[0], data.qpos[1], 0.12]
            window.sync()
            time.sleep(0.01)
