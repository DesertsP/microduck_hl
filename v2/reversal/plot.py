"""Plot matched timing examples from measured rows. No extrapolated poses."""

from argparse import ArgumentParser
from html import escape
from xml.etree import ElementTree
from .diagnose import HERE, read, require


def draw(data):
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1140" viewBox="0 0 1600 1140">',
           '<title>标准垫 0.14 m/s 收步后的配对俯仰变化</title>',
           '<desc>四组开发样本，分别展示 IMU 延迟、中值、漏读及自主收稳。横轴为控制帧，纵轴为俯仰度数。</desc>',
           '<rect width="1600" height="1140" fill="#f3f5f7"/>',
           '<g font-family="Segoe UI, Microsoft YaHei, Noto Sans CJK SC, sans-serif">']
    ink, muted, grey, blue, red = "#13263c", "#4a6277", "#ccd6dd", "#166797", "#c4442f"

    def text(x, y, value, size=18, color=ink, bold=False, align="start"):
        svg.append(f'<text x="{x}" y="{y}" text-anchor="{align}" font-size="{size}" '
                   f'font-weight="{600 if bold else 400}" fill="{color}">{escape(str(value))}</text>')

    def line(x1, y1, x2, y2, color, width=1, dash=""):
        style = f' stroke-dasharray="{dash}"' if dash else ""
        svg.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{color}" '
                   f'stroke-width="{width}"{style}/>')

    text(52, 56, "收步后，何时出现反摆？", 34, bold=True)
    text(53, 97, "q09 开发样本  ·  标准垫  ·  请求 0.14 m/s  ·  执行延迟 30 ms  ·  t250 停令  ·  50 Hz", 22, muted)
    panels = [
        (9656009, "增加一帧 IMU 延迟", "无额外 IMU 延迟", "IMU 延迟 20 ms",
         (0, "native", False, False), (20, "native", False, False), "t291 总倾角首次达 10°，t305 跌倒。"),
        (9656002, "应用逐轴三点中值", "原始观测", "因果中值，无额外延迟",
         (0, "native", False, False), (0, "native", True, False), "t300 总倾角首次达 10°，t311 跌倒。"),
        (9656011, "停令帧漏读一次", "正常读取，IMU 20 ms", "漏读 t250，IMU 20 ms",
         (20, "native", False, False), (20, "native", False, True), "t251 收到停令，t278 总倾角首次达 10°，t329 跌倒。"),
        (9656015, "低压下反摆后收稳", "帧末真值", "控制器观测，IMU 20 ms",
         (20, "low", False, False), (20, "low", False, False), "t294 总倾角首次达 10°。未跌倒，滑移与停距超限。"),
    ]
    for i, (seed, title, one, two, ref, alt, note) in enumerate(panels):
        x = 45 + (i % 2) * 770
        y = 132 + (i // 2) * 458
        svg.append(f'<rect x="{x}" y="{y}" width="740" height="431" rx="16" fill="#ffffff"/>')
        text(x+26, y+41, f"{chr(65+i)}  {title}", 24, bold=True)
        text(x+710, y+40, seed, 19, muted, align="end")
        for x0, color, label in ((x+30, blue, one), (x+350, red, two)):
            line(x0, y+74, x0+27, y+74, color, 4)
            text(x0+38, y+80, label, 18, color)
        def X(t):
            return x + 78 + (t-250)*6.33
        def Y(p):
            return y + 106 + (12-p)*4.2
        svg.append(f'<rect x="{X(250)}" y="{Y(12)}" width="126.6" height="{60*4.2}" fill="#e9f2f6"/>')
        for p in (4, 0, -8, -20, -30, -40):
            level = "#71899c" if p == 0 else grey
            line(X(250), Y(p), X(350), Y(p), level, 1.2, "5 5" if p in (4,-8) else "")
            text(x+65, Y(p)+5, f"{p}°", 15, muted, align="end")
        for t in range(250, 351, 20):
            line(X(t), Y(12), X(t), Y(-48), grey)
            text(X(t), y+377, t, 16, muted, align="middle")
        for side, config, color in ((0, ref, blue), (1, alt, red)):
            imu, power, median, drop = config
            row, series = data[seed, "mat", "short14", imu, 30, power, median, drop]
            field = "pitch_end" if side == 0 and i == 3 else "pitch_sensed"
            if side:
                require(row["first10"] == (291, 300, 278, 294)[i] and
                        (row["ticks"]-1 if row["fall"] else None) == (305, 311, 329, None)[i], "caption")
            samples = [(t, p) for t, p, ok in zip(series["t"], series[field], series["read"])
                       if ok and t >= 250]
            require(all(-48 <= p <= 12 for _, p in samples), "axis overflow")
            points = " ".join(f"{X(t):.2f},{Y(p):.2f}" for t, p in samples)
            dash = ' stroke-dasharray="6 4"' if field == "pitch_end" else ""
            svg.append(f'<polyline fill="none" stroke="{color}" stroke-width="3" stroke-linejoin="round" '
                       f'points="{points}"{dash}/>')
            if row["fall"]:
                tx, angle = samples[-1]
                svg.append(f'<circle cx="{X(tx)}" cy="{Y(angle)}" r="5.5" fill="{red}"/>')
        text(x+28, y+413, note, 18, ink)
    text(54, 1077, "横轴为零基控制帧，纵轴为有符号俯仰角。浅蓝为 t250–269，水平虚线为 +4° 和 −8°。红点表示终止帧。", 20, muted)
    text(54, 1111, "A–C 均画控制器实际收到的读数。D 叠加帧末姿态真值。总倾角包含横滚，不能从俯仰曲线单独读出。", 20, muted)
    svg.extend(["</g>", "</svg>", ""])
    raw = "\n".join(svg).encode("utf8")
    ElementTree.fromstring(raw)
    return raw


if __name__ == "__main__":
    p = ArgumentParser(description=__doc__)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    results, _ = read()
    raw = draw(results)
    target = HERE / "reversal.svg"
    if args.check:
        require(raw == target.read_bytes(), "different chart")
    else:
        with target.open("xb") as f:
            f.write(raw)
    print(len(raw), "bytes")
