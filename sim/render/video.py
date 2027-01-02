"""Optional local H.264 MP4 replay of freshly simulated MuJoCo poses, without audio."""

import shutil
import tempfile
from pathlib import Path

import imageio_ffmpeg as ffmpeg
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

from .viewer import decorate, frame, set_pose

SIZE = (960, 544)
PHASES = (
    "Standing",
    "Fallen",
    "Preparing",
    "Rolling",
    "Checking posture",
    "Rising",
    "Recovered",
    "Locked out",
)


def stage(row, tick):
    if row["task"] == "recovery":
        transitions = [(t, int(phase)) for phase, t in row["phase_ticks"].items() if t <= tick]
        return PHASES[max(transitions)[1]] if transitions else "Initial pose"
    if row["task"] == "skill":
        if row.get("at") is not None and tick >= row["at"]:
            return "Locked out"
        if row.get("skill") == "from_seated":
            return "Seating" if tick < 150 else ("Rising" if tick < 250 else "Settling")
        if tick < 50:
            return "Preparing"
        if tick >= row.get("j", row["ticks"]):
            return "Settling"
        if row.get("effect", {}).get("contact_tick") == tick:
            return "Ball contact"
        if row["skill"] == "sitstand":
            return "Sitting" if tick < 150 else "Rising"
        return "Action"
    return "Walking" if row["task"] != "stand" else "Standing"


def overlay(image, name, row, i, rate, fonts):
    large, small = fonts
    w, h = SIZE
    draw = ImageDraw.Draw(image, mode="RGBA")
    ink, dim, mint = "#f5f9fc", "#bccbda", "#72e2c3"
    draw.rectangle((0, 0, w, 54), fill=(11, 23, 37, 230))
    draw.text((22, 17), "MICRODUCK   /   SIM", font=small, fill=mint)
    draw.text((213, 12), name.replace("_", " ").title(), font=large, fill=ink)
    draw.text((w - 22, 26), f"PURE C     {rate:g}x", anchor="rm", font=small, fill=dim)
    draw.rectangle((0, h - 48, w, h), fill=(11, 23, 37, 230))
    label = stage(row, max(0, i - 1))
    if i == row["ticks"]:
        passed = row.get("confirmed", row["success"])
        label = "Pass" if passed else "Not passed"
        if not passed:
            mint = "#ffad81"
    draw.text((22, h - 24), label, anchor="lm", font=small, fill=mint)
    draw.text(
        (w - 22, h - 24),
        f"{i / 50:.2f} / {row['ticks'] / 50:.2f} s",
        anchor="rm",
        font=small,
        fill=ink,
    )
    span = w - 410
    draw.rectangle((204, h - 25, 204 + span, h - 22), fill="#445568")
    draw.rectangle((204, h - 25, 204 + round(span * i / row["ticks"]), h - 22), fill=mint)
    return image


def render(output, model, poses, name, row, rate):
    """Render after scoring. Publish only a complete, decodable new file."""
    decorate(model, name)
    model.vis.global_.offwidth, model.vis.global_.offheight = SIZE
    data = mj.MjData(model)
    camera, opt = mj.MjvCamera(), mj.MjvOption()
    opt.geomgroup[3] = 0
    frame(camera, poses, name, 0, True)
    fonts = [ImageFont.load_default(size=s) for s in (25, 17)]
    fps = min(50.0, 50.0 * rate)
    stride = 2 if rate == 2.0 else 1
    with tempfile.TemporaryDirectory() as tmp:
        path = str(Path(tmp) / "replay.mp4")
        video = ffmpeg.write_frames(
            path,
            SIZE,
            fps=fps,
            codec="libx264",
            quality=8,
            output_params=["-preset", "veryfast", "-threads", "2", "-movflags", "+faststart"],
        )
        written = 0
        video.send(None)
        try:
            with mj.Renderer(model, height=SIZE[1], width=SIZE[0]) as renderer:
                for i in [*range(0, len(poses) - 1, stride), len(poses) - 1]:
                    set_pose(model, data, poses, i)
                    frame(camera, poses, name, i)
                    renderer.update_scene(data, camera=camera, scene_option=opt)
                    image = Image.fromarray(renderer.render())
                    pixels = overlay(image, name, row, i, rate, fonts).tobytes()
                    video.send(pixels)
                    written += 1
                for _ in range(round(fps)):
                    video.send(pixels)
                    written += 1
        finally:
            video.close()
        if ffmpeg.count_frames_and_secs(path)[0] != written:
            raise RuntimeError("Video encoding incomplete")
        output.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "rb") as src, output.open("xb") as dest:
            shutil.copyfileobj(src, dest)
