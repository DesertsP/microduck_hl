"""Capture completed low-frequency system activity without restarting the sampler."""
from datetime import datetime, timezone, timedelta
import gzip, hashlib, json, math, statistics, sys
from pathlib import Path

tz=timezone(timedelta(hours=8))
def date(t):
    return datetime.fromtimestamp(t,tz).isoformat(timespec='seconds')


def report():
    raw=Path("runs/resources.jsonl").read_bytes()
    records=[json.loads(b) for b in raw.splitlines()]
    now=[r["epoch"] for r in records]
    clock=json.loads(Path("experiment01/clock.json").read_bytes())
    assert clock["start_epoch"]<=min(now)<max(now)<clock["end_epoch"]
    assert all(x<y for x,y in zip(now,now[1:]))
    for r in records:
        try:
            gpu=list(map(float,r["gpu"].split(",")))
            if len(gpu)==5:
                r.update(dict(zip(["gpu_percent","gpu_degC","gpu_watts","gpu_MiB","gpu_sm_MHz"],gpu)))
        except (KeyError,ValueError):
            continue
    def stats(a):
        a=sorted(a)
        if not a:
            return dict(n=0)
        return dict(n=len(a),mean=round(statistics.mean(a),2),median=round(statistics.median(a),2),
            p95=a[math.ceil(len(a)*.95)-1],min=min(a),max=max(a))
    out=dict(n=len(records),start=date(now[0]),end=date(now[-1]),
        raw_sha256=hashlib.sha256(raw).hexdigest(),
        interval=stats([round(b-a,2) for a,b in zip(now,now[1:])]),
        cpu_at_least_90=sum(r.get("cpu_percent",0)>=90 for r in records),
        gpu_at_least_90=sum(r.get("gpu_percent",0)>=90 for r in records))
    for k in ["cpu_percent","gpu_percent","gpu_degC","gpu_watts","gpu_MiB","gpu_sm_MHz","avail_gib","free_gib"]:
        out[k]=stats([r[k] for r in records if k in r])
    out["hourly"]={}
    for key in sorted({date(t)[:13] for t in now}):
        group=[r for r in records if date(r["epoch"])[:13]==key]
        out["hourly"][key]={k:stats([r[k] for r in group if k in r]) for k in ("cpu_percent","gpu_percent")}
    return out,raw


def main():
    info,raw=report()
    print({k:v for k,v in info.items() if k!="hourly"})
    if sys.argv[1:]!=["--seal"]:
        return
    assert raw==Path("runs/resources.jsonl").read_bytes()
    folder=Path("experiment01/evidence")
    with (folder/"resources.jsonl.gz").open("xb") as f:
        f.write(gzip.compress(raw,mtime=0))
    assert gzip.decompress((folder/"resources.jsonl.gz").read_bytes())==raw
    with (folder/"resources.json").open("x",encoding="utf-8") as f:
        json.dump(info,f,indent=1)
        f.write("\n")
    cpu,gpu=info["cpu_percent"],info["gpu_percent"]
    text=f"""
### 整机资源采样

[分时统计](evidence/resources.json) · [原始日志](evidence/resources.jsonl.gz) · [采集器](resources.py) · [汇总](review/telemetry.py)

从 {info['start']} 至 {info['end']}，共 {info['n']:,} 个整机样本，采样间隔中位 {info['interval']['median']} 秒。CPU 平均 {cpu['mean']}%，中位 {cpu['median']}%，{info['cpu_at_least_90']:,} 次 ≥90%。GPU 平均 {gpu['mean']}%，峰值 {gpu['max']}%，显存用量最高 {info['gpu_MiB']['max']:.0f} MiB。可用内存最低 {info['avail_gib']['min']} GiB，磁盘可用空间最低 {info['free_gib']['min']} GiB。数据包括机器上其他进程，GPU 只取采样时刻，首段及最后收尾没有连续采样。不能把整机读数当成本项目独占率，也不能据此推算每回合能耗。
"""
    with Path("experiment01/REPORT.md").open("a",encoding="utf-8") as f:
        f.write(text)


if __name__=="__main__":
    main()
