"""Build an offline HTML video gallery from new physical simulations on this machine."""

import argparse
import json
from pathlib import Path

from ..__main__ import archived_case, evaluate, passed, task_name
from ..rollouts.skills import RISES, SKILLS
from ..session import Night01Session

TITLES = {
    "sitstand": "坐下再站起",
    "crouch": "下蹲",
    "idle_chest": "胸部律动",
    "ground_pick": "低头触达",
    "kick_left": "左脚踢球",
    "kick_right": "右脚踢球",
    "hop_stable": "双足小跳",
    "roulade": "前滚翻",
    "from_seated": "承重坐姿起立",
    "rise_front": "前倒起身",
    "rise_back": "后倒起身",
    "rise_left": "左侧倒地起身",
    "rise_right": "右侧倒地起身",
}


def summary(name, row):
    effect = row.get("effect", {})
    if "roll" in effect:
        return f"转过 {effect['roll']:.1f}°，末段最大倾角 {row['end_tilt']:.1f}°"
    if "speed" in effect:
        return f"球速峰值 {effect['speed']:.2f} m/s，前移 {effect['travel']:.2f} m"
    if "air" in effect:
        return f"连续离地 {effect['air'] * 20} ms，双脚净空 {effect['clearance'] * 1000:.1f} mm"
    if "min_z" in effect:
        return f"喙尖最低 {effect['min_z'] * 1000:.1f} mm，只评触达，未测试抓取"
    if "depth" in effect:
        return f"机身最大下降 {effect['depth'] * 1000:.1f} mm"
    if "cycles" in effect:
        return f"俯仰角范围 {effect['range']:.1f}°，记录 {effect['cycles']} 次向上过零"
    if name in RISES:
        tick = row["phase_ticks"].get("6")
        when = "未进入恢复确认阶段" if tick is None else f"第 {tick} 帧确认恢复"
        return f"{when}，末秒最大倾角 {row['end_tilt']:.1f}°"
    if "loaded" in row:
        return f"初态承重 {row['loaded']}/25 帧，末段漂移 {row['drift'] * 1000:.1f} mm"
    return "本次模拟提前终止，请查阅结果文件"


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, help="New directory. Defaults to runs/gallery[-N]")
    args = cli.parse_args()
    try:
        from .video import render
    except ImportError:
        cli.error("Use uv run --locked --extra video python -m sim.render.gallery")
    folder = args.output
    if folder is None:
        folder = Path("runs/gallery")
        suffix = 1
        while folder.exists():
            suffix += 1
            folder = Path(f"runs/gallery-{suffix}")
    if folder.exists():
        cli.error("Specify a new directory to keep earlier results intact")
    folder.mkdir(parents=True)
    trials = [
        dict(
            id="independent",
            seed=0,
            family=0,
            world="nominal",
            task="skill" if key in SKILLS else "recovery",
            mode="floor" if key in RISES else None,
            command=RISES.get(key, key),
        )
        for key in (*SKILLS, *RISES)
    ]
    trials.append(archived_case("r023296"))
    session = Night01Session()
    clips = []
    for i, case in enumerate(trials, 1):
        name = task_name(case)
        sample = case["id"] != "independent"
        slug = name if not sample else name + "-" + case["id"]
        print(f"[{i}/{len(trials)}] {slug}", flush=True)
        poses = []
        row = evaluate(session, case, poses)["code"]
        render(folder / (slug + ".mp4"), session.skills.model, poses[0], name, row, 1.0)
        details = dict(case=case, controller=session.manifest["id"], passed=passed(row), result=row)
        (folder / (slug + ".json")).write_bytes(
            json.dumps(details, indent=2, allow_nan=False).encode()
        )
        clips.append(
            dict(
                title=TITLES[name],
                name=name,
                slug=slug,
                sample=sample,
                passed=passed(row),
                summary=summary(name, row),
                seconds=row["ticks"] / 50,
                problems=row.get("hard", []) + row.get("errors", []),
            )
        )
    template = Path(__file__).with_name("gallery.html").read_text("utf-8")
    index = folder / "index.html"
    index.write_bytes(template.replace("/*CLIPS*/[]", json.dumps(clips)).encode())
    print(index.resolve())


if __name__ == "__main__":
    main()
