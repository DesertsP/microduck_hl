# 真机运行时与离线构建（`real/`）

[项目首页](../README.md) · [控制策略](../policies/README.md) · [离线仿真](../sim/README.md) · [架构指南](../docs/ARCHITECTURE.md)

本目录保存 HD1910 真机 `control.69`（`robotd`）的离线适配构建脚本与现场实测档案，**全部 Python 工具保持 100% 标准库（零仿真/MuJoCo 依赖）**。

**默认构建只接受离线检查和模拟后端，不能接管硬件。** 仓库不自动安装、重启服务、开扭矩或发出运动指令。

## 目录分工

| 子目录 | 作用 |
|---|---|
| [runtime69/](runtime69/README.md) | 上游 `control.69@4d60c30` 离线源码恢复脚本与原生接入基线补丁 |
| [q09/](q09/build.py) | `night01_main` 的 Q08/Q09 离线固件构建、20 场景模拟总线回归（`service/`、`evidence/`、[Q08](q09/Q08.md)、[Q09](q09/Q09.md)） |
| [fusion/](fusion/PROGRESS.md) | `fusion_v1` + `policies/supervisor/` 的 m02/m03 服务叠加器（[build_overlay.py](fusion/build_overlay.py)）、实机录波复算（[field_compare.py](fusion/field_compare.py)）与实测报告 |

## 已有证据边界

| 版本 | 已有证据 | 尚未确认 |
|---|---|---|
| [q08 真机试走](q09/Q08.md) | 一台机器人、三段手柄接管、5,961 帧行走写入，结束时确认卸力 | 实际速度、10 m 路线、倒地原因与同条件原版对比 |
| [q09 动作接入](q09/Q09.md) | 行走加八项动作，主机模拟覆盖 20 个场景。后续有[木地板和软垫试走反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/FIELD.md) | 同指令跨地面对照、逐项带载完成率与切换稳定性 |
| [Fusion m01–m03](fusion/PROGRESS.md) | 10,450 帧板端回放 + 960 组四方仿真 + 实机带载与起身末段阻尼验证（[部署](fusion/DEPLOY.md) / [实测](fusion/FIELD.md) / [阻尼](fusion/BRAKE.md)） | 完整三方同条件真机对照与电源抗脱落保护 |

## 离线构建与核验命令

### 1. Q09（`night01_main`）离线构建与模拟总线回归
```sh
python3 -I -B -S policies/verify.py
python3 -I -B -S real/q09/build.py --upstream /path/to/control69 \
  --contract /private/deployment-contract.json --out /private/q09-host --target host
```

模拟总线回归（20 个场景，临时 Unix 套接字，不接触真机总线）：
```sh
out=/private/q09-host
python3 -I -B -S real/q09/service/fixture.py "$out/target/debug/robotd" \
  "$out/test" "$out/test/fixture.toml" \
  normal handling inclined drop1 drop5 stale continuous \
  sit_toggle crouch idle_chest ground_pick kick_left kick_right hop_stable roulade \
  overlap drop_action cancel padlost chain09 > "$out/host.jsonl"
python3 -I -B -S real/q09/review_q09.py --rerun "$out/host.jsonl"
```

### 2. Fusion m02 / m03 服务叠加源码生成与实测遥测复算
```sh
python3 -B real/fusion/build_overlay.py --base /path/to/verified-q12-base \
  --out /private/fusion-m03 --variant m03
python3 -I -B -S real/fusion/field_compare.py --check
```
