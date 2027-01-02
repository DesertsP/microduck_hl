# Fusion v1 策略包（`policies/fusion_v1`）

本目录是 Microduck-HL 当前主推的**全程联合优化纯 C 控制器**（抗推、护身、跌倒起身、续行与坐立交接），与 [night01_main](../night01_main/manifest.json) 并列为一等冻结策略包。

## 文件清单
- `walk.c.gz`：冻结运动/抗推/跌倒起身 C 单元（无损 gzip 压缩）。
- `sit.c.gz`：冻结坐姿站起与交接 C 单元（无损 gzip 压缩）。
- `gains.json`：12 项锁定的 G37 增益参数与来源摘要（完整历史记录见只读标签 `archive/research-20270102`）。
- `lock.json`：源码、教师哈希与冻结元数据锁文件。

运行时共用 `policies/night01_main/constants.bin`，无需神经网络推理库或外部权重文件。搭配 `csrc/manual/{manual.c, brake.c}` 可启用手柄遥控（m02）与 95 ms 前瞻起身阻尼制动（m03）。

核验命令（零依赖标准库）：
```sh
python -I -B -S policies/verify.py
```
