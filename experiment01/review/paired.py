"""Additional read-only comparisons of the independent stress panels.
Run from repo root as python -m experiment01.review.paired mass (or drive).
"""
import csv
import json
import sys
from collections import Counter
from pathlib import Path
import numpy as np
from .. import special


def audit(root):
    rows = [json.loads(l) for l in (root / "audit.jsonl").open("rb")]
    assert len(rows) == len({(r["name"], r["seed"]) for r in rows}) == 62*33
    axes = np.array([r["principal"][1:] for r in rows])
    triangle = axes.sum(axis=2) - 2 * axes.max(axis=2)
    ev = np.linalg.eigvalsh([r["tensor"] for r in rows])
    grams = np.array([r["g"] for r in rows])
    assert np.max(np.abs(grams-820)) < 1.e-8
    assert min(axes.min(), triangle.min(), ev.min()) > 0
    return dict(n=len(rows), mass_error_g=float(np.abs(grams-820).max()),
                min_principal=float(axes.min()), min_triangle=float(triangle.min()),
                min_eigenvalue=float(ev.min()),
                residual_max=np.max([r["residual"] for r in rows], axis=0).tolist())


def main(label):
    assert label in ("mass","drive")
    stem = "weights" if label == "mass" else "drive"
    base = Path("runs") / (label + "_pair")
    destination = Path("experiment01/evidence") / (label + "_paired")
    panels = {}
    for key in ("ref","code"):
        d, panels[key] = special.load(stem+"_"+key)
    with (base/"effects.csv").open(encoding="utf-8-sig", newline="") as f:
        effects = {(r["name"], r["policy"], float(r["vx"])):r for r in csv.DictReader(f)}
    assert len(effects) == len(d["cases"]) * 6
    details = []
    output = ["# " + ("固定总质量" if label=="mass" else "驱动与时序") + "专项逐条件结果", "",
              "每格为纯代码 / velstand 导出。每种条件 32 个同机配对，重复使用机器，标称样机 seed 0 单列。通过数按原标准及 50 cm 修订，跌倒和其他原因可重叠。变化为相对同策略 nominal 的通过数变化，不能解读为独立样本显著性。表内正负号按程序定义。详见同名 CSV。", ""]
    for t,v in [("stand",0.), ("long",.16), ("long",.20)]:
        output += ["## " + ("600 s 受扰站立" if not v else f"10 m · {v:.2f} m/s"), "",
                   "| 条件 | 通过 /32 | 变化 | 跌倒 | 硬失败 | 滑移 P95 mm | 峰值倾角 P95 ° | " +
                   ("最大横偏 P95 mm | 终点横漂中位 mm | 终点偏航中位 ° |" if v else "恢复满 60 次 |"),
                   "|---|" + "---:|" * (9 if v else 7)]
        for name in d["cases"]:
            ids=[(i,name,t,v) for i in range(d["first"],d["first"]+d["n"])]
            assert len(ids)==32
            pair=Counter()
            for i in ids:
                x,y = panels["code"][i], panels["ref"][i]
                assert all(x.get(k)==y.get(k) for k in ("fixed","config"))
                pair[int(x["success"]),int(y["success"])] += 1
            columns=[]
            for policy, key in (("code","code"),("onnx","ref")):
                r = effects[name,policy,v].copy()
                a = [panels[key][i] for i in ids]
                r.update(code_only=pair[1,0], onnx_only=pair[0,1], both=pair[1,1], neither=pair[0,0],
                         full_recovery=sum(b.get("recovered")==60 for b in a) if not v else "",
                         condition=json.dumps(d["cases"][name],separators=(",",":")))
                assert int(r["passed"])==sum(b["success"] for b in a)
                details.append(r)
                def fmt(field, scale=1):
                    return f"{float(r[field])*scale:.1f}" if r[field] else "—"
                change=int(r["passed"])-int(effects["nominal",policy,v]["passed"])
                columns.append([r["passed"],f"{change:+}",r["fall"],r["hard"],
                                fmt("slip_p95_abs",1000),fmt("tilt_p95_abs")] +
                               ([fmt("peak_lateral_p95_abs",1000),fmt("final_y_median",1000),
                                 fmt("final_yaw_median")] if v else [str(r["full_recovery"])]))
            output.append("| " + name + " | " + " | ".join(" / ".join(z) for z in zip(*columns))+" |")
        output.append("")
    report=dict(panel=label,n=len(details), rows_per_policy=len(panels["code"]))
    if label=="mass":
        report["inertia"]=audit(Path("runs/weights_code"))
    print(report)
    with destination.with_suffix(".csv").open("x", encoding="utf-8-sig", newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(details[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(details)
    with destination.with_suffix(".md").open("x",encoding="utf8",newline="\n") as f:
        f.write("\n".join(output)+"\n")
    with destination.with_suffix(".json").open("x") as f:
        json.dump(report,f,indent=2)


if __name__=="__main__":
    main(sys.argv[1])
