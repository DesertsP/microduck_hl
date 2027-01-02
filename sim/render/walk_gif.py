"""Render the README r004096 vs r004852 comparison GIF from two verified MuJoCo runs."""

import argparse
import subprocess
from pathlib import Path

import imageio_ffmpeg as ffmpeg
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..__main__ import archived_case, compare, evaluate
from ..session import Night01Session
from .viewer import frame, set_pose

CASES = ("r004096", "r004852")
WIDTH, HEIGHT = 448, 274
END = 241


def simulate(session, key):
    case = archived_case(key)
    poses = []
    rows = evaluate(session, case, poses)
    compare(rows, case)
    row = rows["code"]
    ref = row["reference"]
    if not (
        ref["same_trajectory"]
        and ref["same_verdict"]
        and case["vx"] == 0.16
        and case["task"] == "long"
        and row["success"] == (key == CASES[0])
        and (row["success"] or (row["ticks"] == END and "fall" in row["hard"]))
    ):
        raise SystemExit(f"{key} differs from the archive. Render on the reference platform.")
    return session.sim.m, poses[0]


def strip(tick, poses, fonts, top):
    label, small = fonts
    bar = Image.new("RGB", (WIDTH * 2, 44), "#0f1c2b")
    draw = ImageDraw.Draw(bar)
    ink, dim = "#f4f7fb", "#aebed1"
    if top:
        draw.text((18, 22), "MICRODUCK   /   MuJoCo", font=label, fill=ink, anchor="lm")
        draw.text(
            (WIDTH, 22),
            "10 m     /     0.16 m/s     /     PURE C",
            font=small,
            fill=dim,
            anchor="mm",
        )
        draw.text((2 * WIDTH - 18, 22), f"{tick / 50:.2f} s", font=label, fill=ink, anchor="rm")
        draw.rectangle((0, 42, int(2 * WIDTH * tick / END), 43), fill="#68cacf")
    else:
        for side, (key, q, accent) in enumerate(
            zip(CASES, poses, ("#82e3c3", "#ffb185"), strict=True)
        ):
            x = WIDTH * side
            draw.text((x + 18, 22), key, font=label, fill=accent, anchor="lm")
            draw.text(
                (x + 128, 22),
                "Pass at 10 m" if not side else "Fall at 4.82 s",
                font=small,
                fill=ink,
                anchor="lm",
            )
            draw.text(
                (x + WIDTH - 18, 22),
                f"x  {q[tick, 0] * 100:+.1f} cm",
                font=label,
                fill=ink,
                anchor="rm",
            )
    return np.asarray(bar)


def frames(runs):
    poses = [q for _, q in runs]
    fonts = [ImageFont.load_default(size=size) for size in (19, 16)]
    views = []
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    try:
        for m, q in runs:
            m.vis.global_.offwidth, m.vis.global_.offheight = WIDTH, HEIGHT
            cam = mj.MjvCamera()
            frame(cam, q, "long", 0, True)
            cam.azimuth = 116.0
            cam.elevation = -14.0
            cam.distance = 0.53
            views.append((m, mj.MjData(m), cam, mj.Renderer(m, height=HEIGHT, width=WIDTH), q))
        for tick in [*range(0, END - 1, 4), END]:
            panels = []
            for model, data, camera, renderer, q in views:
                set_pose(model, data, q, tick)
                camera.lookat[:2] = q[max(0, tick - 8) : min(END + 1, tick + 9), :2].mean(axis=0)
                renderer.update_scene(data, camera=camera, scene_option=opt)
                panels.append(renderer.render())
            pixels = np.hstack(panels)
            pixels[:, WIDTH - 1 : WIDTH + 1] = (15, 28, 43)
            yield np.vstack(
                [strip(tick, poses, fonts, True), pixels, strip(tick, poses, fonts, False)]
            )
    finally:
        for _, _, _, renderer, _ in views:
            renderer.close()


def encode(path, samples, width, height, stride):
    cmd = [
        ffmpeg.get_ffmpeg_exe(),
        "-nostdin",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{width}x{height}",
        "-r",
        f"50/{stride}",
        "-i",
        "-",
        "-filter_complex_threads",
        "1",
        "-filter_complex",
        "split[a][b];[a]palettegen=max_colors=192[p];[b][p]paletteuse=dither=none",
        "-loop",
        "0",
        "-final_delay",
        "100",
        str(path),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        for pixels in samples:
            encoder.stdin.write(pixels.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit("GIF encoding failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="A new .gif file")
    path = parser.parse_args().output
    if path.exists() or path.suffix.lower() != ".gif":
        parser.error("Provide a new .gif path")
    runs = [simulate(Night01Session(), key) for key in CASES]
    encode(path, frames(runs), 2 * WIDTH, HEIGHT + 88, 4)


if __name__ == "__main__":
    main()
