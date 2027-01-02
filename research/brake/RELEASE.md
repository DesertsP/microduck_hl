# Microduck Q13 Brake · 离线研究版 1.0

此版交付冻结纯 C 候选 earlier，保留原 impulse 步行。坐起第 73 帧后使用预判反馈，50 Hz 运行，无神经网络依赖。未更换机器人默认配置，未做 ARM 服务接入，不能作为可直接安装的固件。

## 先看结果

- 阅读 [六臂对照](REPORT.md)，浏览器打开 [交互图表](COMPARISON.html)。
- 每版 4,608 条独立前推，新版跌 387 次，旧版 699，原交接 ONNX 523，同交接 ONNX 201。新版完成 4,097 条。
- 后推比旧版多跌 53 次，长观察高延迟木地新增 2 跌。第二例实测后仰未对齐。[校准](CALIBRATION.md)。
- 未将 advance 的任务管理和步行接入此版。[兼容性风险](COMPATIBILITY.md)包含任务许可差异及回调替换实验。

## 交付与核验

- 压缩包根目录下的 `controller.c` 是已重建源码，SHA-256 为 `503056db08ae17f8830eb1feca99d78b7e85d424b22a6cc2b7461a20276c4458`。仓库对应冻结提交 ce64044。参数见 [lock.json](freeze/lock.json)。常量为 `policies/night01_main/constants.bin`。
- 在解压目录运行 `python -I -B brake/portable.py` 校验并复算。加上 `--write` 会独占写入 `local/brake/reconstructed.c`，可与根目录源码逐字节比较。需要 Python 3.11 或更高版本。压缩包的来源提交和各文件校验见 `COMMIT.txt`、`SHA256SUMS.txt`。
- 在完整仓库根目录可用 `python -B -m brake.package local/brake/review.zip` 生成校验包。压缩包提供源码、结果和复算所需子集，完整模拟依赖和跨项目链接见 [主仓库](https://github.com/DesertsP/microduck_hl)。不包含私有遥测、密码、网络脚本或可执行固件。
