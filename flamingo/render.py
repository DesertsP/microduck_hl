"""Make a real-time GIF from two fresh, paired nominal physics rollouts."""
import argparse
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .evaluate import HZ, TICKS, Runtime, policy, replay, score, support

WIDTH, HEIGHT = 368, 360
STRIDE = 16  # 200 Hz / 16 = 12.5 fps, exactly 80 ms per GIF frame.


def view(model):
    model.vis.global_.offwidth = WIDTH * 2
    model.vis.global_.offheight = HEIGHT * 2
    model.vis.global_.fovy = 34
    model.vis.headlight.ambient[:] = [.38, .41, .44]
    model.vis.headlight.diffuse[:] = [.44, .41, .38]
    model.light_pos[0] = [.18, -.19, .46]
    model.light_dir[0] = [-.42, .44, -.79]
    model.light_diffuse[0] = [.46, .435, .41]
    model.mat("groundplane").reflectance[0] = .07
    model.mat("groundplane").texrepeat[:] = [.665, .665]
    camera = mj.MjvCamera()
    camera.azimuth, camera.elevation, camera.distance = 204, -10, .658
    camera.lookat[:] = [.005, 0, .124]
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    return camera, opt


def timed_run(rt, version):
    q, y, samples = replay(rt, policy(version), 0)
    result = score(rt.sim.m, q, y, samples)
    print(version, result["sim_sha256"], result["target_s"])
    if not result["stable_end"] or (version == "v3" and not result["pass_30mm_2s"]):
        raise RuntimeError(f"Nominal motion failed for {version}")
    h = samples[:, 3]
    valid = support(samples) & (h >= 25) & (h <= 35)
    ticks = np.arange(1, len(h) + 1)
    best = np.maximum.accumulate(ticks - np.maximum.accumulate(ticks * ~valid)) / HZ
    return q, h, best


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    path = parser.parse_args().output
    if path.exists() or path.suffix.lower() != ".gif":
        parser.error("Specify an unused .gif output path")
    rt = Runtime()
    tracks = [timed_run(rt, name) for name in ("v2", "v3")]
    model = rt.sim.m
    data = mj.MjData(model)
    camera, opt = view(model)
    title = ImageFont.load_default(size=18)
    small = ImageFont.load_default(size=15)
    frames = []
    with mj.Renderer(model, height=HEIGHT * 2, width=WIDTH * 2) as renderer:
        for i in range(STRIDE, TICKS * 4 + 1, STRIDE):
            panel = Image.new("RGB", (WIDTH * 2 + 2, HEIGHT + 76), "#102232")
            draw = ImageDraw.Draw(panel)
            for j, (poses, heights, best) in enumerate(tracks):
                data.qpos[:] = poses[i]
                data.time = i / HZ
                mj.mj_forward(model, data)
                renderer.update_scene(data, camera=camera, scene_option=opt)
                image = Image.fromarray(renderer.render()).resize((WIDTH, HEIGHT), Image.Resampling.LANCZOS)
                x = j * (WIDTH + 2)
                panel.paste(image, (x, 36))
                color = ("#92dfd3", "#ffd078")[j]
                label = ("V2   Brief lift", "V3   Single-leg balance")[j]
                draw.text((x + 13, 18), label, font=title, anchor="lm", fill=color)
                draw.text((x + WIDTH - 13, 18), f"{max(0, heights[i-1]):.1f} mm",
                          font=title, anchor="rm", fill="white")
                held = best[i-1]
                draw.text((x + 13, HEIGHT + 54), "Best hold at 25-35 mm",
                          font=small, anchor="lm", fill="#ccdeeb")
                draw.text((x + WIDTH - 13, HEIGHT + 54), f"{held:.2f} / 2.00 s",
                          font=small, anchor="rm", fill=color)
                draw.line((x, HEIGHT + 73, x + round(WIDTH * min(1, held/2)), HEIGHT + 73),
                          fill=color, width=3)
            frames.append(panel.quantize(colors=192, method=Image.Quantize.FASTOCTREE))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as out:
        frames[0].save(out, format="GIF", save_all=True, append_images=frames[1:],
                       duration=80, loop=0, optimize=True)


if __name__ == "__main__":
    main()
