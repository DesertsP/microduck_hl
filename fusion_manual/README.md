# Fusion 手柄遥控版

[真机部署](DEPLOY.md) · [现场手柄试验](FIELD.md) · [起身制动对照](BRAKE.md) · [部署进展](PROGRESS.md) · [真机主板测试与编译差异](BOARD.md) · [使用板端编译器的复测](zig_summary.json)

Manual 就是手柄遥控。机器人仍用原版 Fusion 控制双腿和身体。手柄版管理指令和动作交接，m03 另在起身末段修正髋部与颈部目标。[原版封存目录](../research/fusion/frozen/)保持原样。

- 推杆走，松杆停。松杆回中包到达的那个周期就把速度要求清零。机身刹停还需要时间。
- 如果暂时收不到新消息，最多沿用旧指令 100 毫秒。上层报告失联、撤权或按下停止时立即清零。100 毫秒是仿真设定，尚未在真机量过。
- 停止后、换人后、断连超时后、坐起或跌倒恢复后，要收到新的回中消息，再推才走。一直推着不会自动续走。
- 跌倒后另需起身许可和周围净空。起身中撤权会锁定。急停、传感器异常、起身后又跌倒也会锁定。松杆不能解除锁定。
- 坐立需要单独授权。这里只测了一次坐下再站起，长按保持和连续多次坐起尚未验收。

[查看结果和不足](REPORT.md) · [手柄处理代码](manual.c) · [仿真入口](run.py) · [逐例结果](results.json) · [分组统计和退步案例](summary.json)

## 如何复跑

在 microduck_hl_layout 下运行。沿用本机 sim 虚拟环境和同级工程现有的 ONNX、Q12、MuJoCo、TinyCC 依赖。最后一步只需标准库。重新仿真会写入本目录的 manifest.json 和 results.json。

```powershell
$env:PYTHONPATH = (Resolve-Path ../microduck_heuristic/.venv/Lib/site-packages).Path
sim/.venv/Scripts/python.exe -B -m fusion_manual.checks
sim/.venv/Scripts/python.exe -B -m fusion_manual.run
python -B fusion_manual/audit.py
```

复跑单个案例可在同一环境调用以下代码。修改 seed 前先在 summary.json 的 regressions 中找对应参数。

```python
from fusion_manual import run
import json
run.load()
rows = json.loads((run.D / "results.json").read_bytes())
case = next(r for r in rows if r["job"][:3] == ["rise", 25, 124750006])
assert run.run(case["job"]) == case
```

## 服务接线

解压校验后的 walk.c，在末尾追加 manual.c，坐立 sit.c 单独编译。只在仿真时追加 bench.c。运行前用 duck_check 核对参数，walk.tune 加载 G37 原版 12 项增益。每台机器人独占清零初始化的 ManualSession 和 4096 个 double 的步行状态。坐立状态独立。保持控制周期 20 毫秒、观测 61 项、输出 14 轴。manual_step 返回 0 才允许使用输出，1 等待不写，2 锁定不写。故障不能由本模块自动重试。

Pad 由可信上层提供。owner 是正的会话编号，换人或序号重启时更换编号。seq 从正数开始，随真实包递增。sent_ms 是真实采样对应的可信单调时间，与 now_ms 同一时钟，不能用每次推理时间给旧包续期。上层在每次调用都要传当前授权、停止、急停和健康信息。座姿按钮必须来自已验证的当前会话。启用时先回中。速度绝对值上限分别为 0.30 m/s、0.18 m/s 和 1.30 rad/s，超界锁定，接入前核对手柄量程。

已完成独立板端回放与临时服务切换，见 [板端记录](BOARD.md)。m02 和 m03 的带载观察见[现场记录](FIELD.md)。Q12 文件原样保留。
