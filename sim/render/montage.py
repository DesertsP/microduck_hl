"""Render the README motion panels from independent, scored 50 Hz rollouts."""

import argparse
from contextlib import ExitStack
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..__main__ import archived_case, compare, evaluate, passed, scenario, task_name
from ..session import Night01Session
from .viewer import decorate, frame, set_pose
from .walk_gif import encode

GROUPS = {
    "skills": ("kick_left", "kick_right", "ground_pick", "hop_stable"),
    "steering": ("back", "left", "ccw", "arcL"),
    "posture": ("sitstand", "from_seated", "crouch", "idle_chest"),
    "recovery": ("rise_front", "rise_back", "rise_left", "rise_right"),
    "roll": ("roulade", "r023296"),
}
W, H, BAR = 416, 234, 38


def metric(name, row):
    e = row.get("effect", {})
    if name.startswith("kick_"):
        return f"Peak ball speed  {e['speed']:.2f} m/s"
    if name.startswith("rise_"):
        return f"Final 1 s   /   max tilt  {row['end_tilt']:.1f}°"
    if name == "ground_pick":
        return f"Lowest beak  {1000 * e['min_z']:.1f} mm"
    if name == "hop_stable":
        return f"Airborne  {20 * e['air']} ms"
    if name in ("crouch", "sitstand"):
        return f"Depth  {1000 * e['depth']:.1f} mm"
    if name == "from_seated":
        return f"Seat loaded  {row['loaded']}/25 frames"
    if name == "idle_chest":
        return f"Pitch range  {e['range']:.1f}°"
    if name == "roulade":
        return f"{e['roll']:.1f}°   /   " + ("PASS" if passed(row) else "FAIL")
    x, y, yaw = row["segments"][0]["actual"]
    if name in ("ccw", "arcL"):
        return f"Turn  {np.degrees(yaw):.1f}°"
    return f"Body {'x' if name == 'back' else 'y'}  {100 * (x if name == 'back' else y):+.1f} cm"


def simulate(key):
    session = Night01Session()
    if key == "r023296":
        case = archived_case(key)
    else:
        args = argparse.Namespace(
            task=key,
            case=None,
            seed=None,
            speed=None,
            mode=None,
            family=None,
            world=None,
            require_exact=False,
        )
        case = scenario(argparse.ArgumentParser(), args)
    poses = []
    result = evaluate(session, case, poses)
    row = result["code"]
    if case["id"] != "independent":
        compare(result, case)
        ref = row["reference"]
        if not (ref["same_trajectory"] and ref["same_verdict"]):
            raise RuntimeError(f"{key} differs from the archive on this platform")
    name = task_name(case)
    (q,) = poses
    model = session.skills.model if session.skills else session.sim.m
    if len(q) != row["ticks"] + 1 or passed(row) != (key != "roulade"):
        raise RuntimeError(f"Unexpected result for {key}. Check the local run before publishing.")
    if name.startswith("kick_") and not np.array_equal(
        q[1:, 35:38], session.skills.arena.trace[: row["ticks"], :3]
    ):
        raise RuntimeError("Ball path differs from the physics trace")
    title = (
        key
        if name != "roulade"
        else ("roulade   /   seed 0" if key == name else "roulade   /   r023296")
    )
    value = metric(name, row)
    print(title, value, row["ticks"], row["trajectory"], flush=True)
    return model, q, name, title, value, passed(row)


def panel(stack, key):
    model, q, name, title, value, ok = simulate(key)
    decorate(model, name)
    model.vis.global_.offwidth, model.vis.global_.offheight = W, H
    data, cam, opt = mj.MjData(model), mj.MjvCamera(), mj.MjvOption()
    opt.geomgroup[3] = 0
    renderer = stack.enter_context(mj.Renderer(model, height=H, width=W))
    frame(cam, q, name, 0, True)
    if name == "left":
        cam.azimuth = 164.0
    if name == "arcL":
        cam.elevation = -34.0
    if name == "hop_stable":
        cam.elevation = -8.0
    center = (q[:, :2].min(0) + q[:, :2].max(0)) / 2
    if name == "roulade":
        cam.lookat[:2] = [0.17, 0.025]
        cam.distance = 0.61
    elif not name.startswith("kick_"):
        cam.lookat[:2] = center
        if name in ("back", "left", "arcL"):
            cam.distance = {"back": 0.76, "left": 0.70, "arcL": 0.78}[name]
    hud = Image.new("RGB", (W, BAR), "#0f1c2b")
    draw = ImageDraw.Draw(hud)
    accent = "#82e3c3" if ok else "#ffb185"
    draw.text(
        (14, BAR / 2), title, anchor="lm", fill="#f4f7fb", font=ImageFont.load_default(size=19)
    )
    draw.text(
        (W - 14, BAR / 2), value, anchor="rm", fill=accent, font=ImageFont.load_default(size=16)
    )
    bar = np.asarray(hud)

    def render(i):
        set_pose(model, data, q, i)
        if name.startswith("kick_"):
            frame(cam, q, name, i)
        renderer.update_scene(data, camera=cam, scene_option=opt)
        tile = np.vstack((renderer.render(), bar))
        tile[H - 2 : H, : round(i * W / (len(q) - 1))] = (
            (104, 202, 207) if ok else (255, 177, 133)
        )
        return tile

    return len(q) - 1, render


def frames(tiles, stride):
    end = max(n for n, _ in tiles)
    for tick in [*range(0, end, stride), end]:
        grid = [render(min(tick, n)) for n, render in tiles]
        image = np.vstack([np.hstack(grid[i : i + 2]) for i in range(0, len(grid), 2)])
        image[:, W - 1 : W + 1] = (15, 28, 43)
        yield image


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output", type=Path, help="A new directory for GIFs")
    cli.add_argument("--group", choices=GROUPS, help="Default: all five groups")
    args = cli.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    for group in [args.group] if args.group else GROUPS:
        stride = 2 if group == "roll" else 4
        with ExitStack() as stack:
            tiles = [panel(stack, key) for key in GROUPS[group]]
            encode(
                args.output / (group + ".gif"),
                frames(tiles, stride),
                2 * W,
                (H + BAR) * (len(tiles) // 2),
                stride,
            )


if __name__ == "__main__":
    main()
