# Fusion 真机部署与实测分析（`real/`）

[项目首页](../README.md) · [控制策略](../policies/README.md) · [离线仿真](../sim/README.md) · [架构指南](../docs/ARCHITECTURE.md)

本目录保存 HD1910 真机 `robotd` 的 **Fusion m02 / m03** 离线源码叠加器、实机遥测复算工具、上游 `control.69` 恢复基线与现场试验档案。**全部 Python 脚本保持 100% 标准库（零 MuJoCo / NumPy 依赖）。**

**安全红线**：本目录不自动连接硬件、不开启扭矩、不重启真机服务，也不收录设备凭证、原厂标定或板端二进制。

## 文件分工

| 路径 | 职责 |
|---|---|
| [build_overlay.py](build_overlay.py) | 从已核验的本地 Q12 源码目录叠加 [policies/fusion_v1](../policies/fusion_v1/README.md) 与 [policies/supervisor](../policies/supervisor/)，参数化生成独立 `fusion-m02` 或 `fusion-m03` 服务源码 |
| [field_compare.py](field_compare.py) | 纯标准库复算真机 m02 / m03 50 Hz 遥测录波中的起身后仰窗口，并与 [benchmarks/fusion_field_m02_m03.json](../benchmarks/fusion_field_m02_m03.json) 逐字段比对 |
| [runtime69/](runtime69/README.md) | 上游 `control.69@4d60c30`（Apache-2.0）离线源码恢复脚本与原生策略接入基线 |
| [reports/](reports/PROGRESS.md) | 真机主板回放（[BOARD](reports/BOARD.md)）、部署流程（[DEPLOY](reports/DEPLOY.md)）、现场试验（[FIELD](reports/FIELD.md)）、起身阻尼对照（[BRAKE](reports/BRAKE.md)）、仿真细表（[REPORT](reports/REPORT.md)） |

## 常用命令

```sh
# 1. 离线生成 Fusion m03（或 --variant m02）真机服务源码
python3 -B real/build_overlay.py --base /path/to/verified-q12-base \
  --out /private/fusion-m03 --variant m03

# 2. 纯标准库复算真机 m02 / m03 遥测窗口并与归档真值核对
python3 -I -B -S real/field_compare.py --check
```

> 历史 Q08 / Q09 离线构建脚本与模拟总线档案保存在只读标签 [`archive/dual-policy-20270102`](https://github.com/DesertsP/microduck_hl/tree/archive/dual-policy-20270102/real/q09)。
