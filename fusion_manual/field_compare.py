"""Summarize the two local recordings without publishing raw telemetry."""
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
from statistics import mean

HERE = Path(__file__).resolve().parent


def _resolve_sysid_root() -> Path:
    if env_dir := os.environ.get("MICRODUCK_SYSID_DIR"):
        return Path(env_dir).expanduser().resolve()
    try:
        from microduck.paths import sysid_dir

        return sysid_dir()
    except ImportError:
        return Path(os.environ.get("MICRODUCK_DEPLOY_DIR", str(HERE.parent.parent / "microduck_deploy"))) / "out" / "sysid"


ROOT = _resolve_sysid_root()
FILES = {
    "m02": "20270102T081436Z-unknown-18446a06/samples.jsonl.gz",
    "m03": "20270102T083451Z-unknown-5e1ca1bd/partial.jsonl.gz",
}


def angle(component):
    return math.degrees(math.asin(max(-1, min(component, 1))))


def summarize(version, name):
    path = ROOT / name
    with gzip.open(path) as stream:
        packets = list(map(json.loads, stream))
    frames = [x for x in packets if x["kind"] == "frame"]
    assert all(x["seq"] == i for i, x in enumerate(frames))
    b = [x["data"] for x in frames]
    status = [x["data"] for x in packets if x.get("method") == "robot.zeroStatus"]
    assert {x["build"] for x in status} == {"mdfusion-" + version}
    g = [x["safety"]["gravity"] for x in b]
    z = [row[2] for row in g]
    pitch = [angle(row[0]) for row in g]
    windows = []
    for i in range(100, len(b)-99):
        if not (z[i] < -.94 <= z[i-1] and max(z[i-100:i]) > -.5 and max(z[i:i+35]) < -.8):
            continue
        block = b[i:i+100]
        windows.append(dict(
            frame=i,
            back_400ms=round(-min(pitch[i:i+20]), 3),
            back_1400ms=round(-min(pitch[i:i+70]), 3),
            fallen_frames=sum(x["safety"]["fallen"] for x in block),
            limp_frames=sum(x["safety"]["limp"] for x in block),
            command_abs_max={k: max(abs(v) for x in block for v in x["move"][k])
                             for k in ("requested", "applied")},
        ))
    result = dict(file=name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  frames=len(b), seconds=round((b[-1]["t_ns"]-b[0]["t_ns"])/1e9,3),
                  end_packet=packets[-1]["kind"]=="end",
                  last_sampled_rise={k:status[-1]["rise"][k] for k in ("attempts","completed","writes")},
                  windows=windows, mean_back_400ms=round(mean(x["back_400ms"] for x in windows),3))
    if version=="m03":
        # Partial final rotation, excluded from the two-second comparison.
        result["tail"] = [dict(frame=i, pitch=round(pitch[i],2),
                               lateral=round(angle(g[i][1]),2),
                               requested=b[i]["move"]["requested"], applied=b[i]["move"]["applied"])
                          for i in range(5129,len(b))]
    return result


if __name__ == "__main__":
    print(json.dumps({v:summarize(v,n) for v,n in FILES.items()}, indent=2))
