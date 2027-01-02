# duck-6376 主板测试

主板回放期间运行 Q12。两次回放在普通用户临时目录里运行独立程序，结束清理。只给程序输入录好的数据，未开启扭矩、归位或发送动作。

## 后续手柄服务试切

在 duck-6376 已确认卸力、safeToRestart 为真时，通过 /run/systemd/system/robotd.service.d/zzzzzzzz-fusion-m01.conf 切到 /opt/robot/mdfusion-m01/robotd-zero。重启整台机器后恢复 Q12。仅重启服务仍保留临时覆盖。回退时先确认卸力和允许重启，只撤销上述临时覆盖，重新加载 systemd 并重启 robotd，复核 Q12 和卸力状态。

板端二进制 SHA-256 为 6f18149a2c776003e2b894a775fa30b9952c4e418edb82d55a3381063656c82b。上游是 q12-expressions。编译脚本见 service.py，模拟启停、倾斜、失联和坐立见 service_checks.jsonl。板端 check-walk 完成 2,975 步、16 次切换。切换后读回 mdfusion-m01、健康、50.03 Hz、已卸力、无动作写入。此处记录切换当时的状态。后续带载试验见 [FIELD.md](FIELD.md)，m02 修复与部署见 [DEPLOY.md](DEPLOY.md)。

行走用 manual_step，坐立用冻结 sit.c 的 duck_action 和 brake_transfer，保留手柄长按坐姿。其他动作使用 walk.c 内的 duck_action 和已有动作参数。动作由 Q12 服务按键调度。初次切换时原有自动起身开关保持关闭，原本禁用的 roller_stand 和 handstand 未改变。

## 2027-01-02 复测

首次 [8,750 帧回放](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/board_tcc_comparison.json) 与 Windows TinyCC 参考出现最大约 0.241 弧度差异。对同一观测，第 11 帧 soft_walk 计算的风险值在 TinyCC 为 0.033154。拆开两个参数后求模得到 0.071320，与 Linux GCC 和 Zig 的结果相符。没有改动冻结源码或针对该差异调参。

使用与板端相同版本的 Zig CC 编译 Windows 的三个 C 对照，保持物理引擎和 ONNX 不变。再次回放 19 个条件，补入实际在仿真中跌倒的恢复、拒绝许可、撤权场景。[10,450 帧](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/board_result.json) 中控制状态差异为零，成功输出的最大绝对差 4.45×10⁻¹⁶ 弧度以内。判断阈值为 10⁻⁶。撤权时 285 帧故障拒写与预期一致。

主板上计时覆盖 Python 调用、输入包装和 C 控制器。中位 0.132 毫秒，P99 为 0.361 毫秒，最长 3.790 毫秒，无超过 20 毫秒的调用。未计入采集、总线、服务调度、写舵机，不能据此确认实时性。原服务进程和累计超期计数在第二轮前后都未变化。

## 同一批仿真条件下的结果

| 场景 | ONNX | Q12 | 冻结 Fusion | 手柄版 |
|---|---:|---:|---:|---:|
| 常规通过 / 960 | 821 | 785 | 361 | 857 |
| 常规跌倒 | 3 | 42 | 0 | 0 |
| 常规硬失败 | 0 | 3 | 0 | 0 |
| 常规限位回合 | 178 | 0 | 0 | 0 |
| 强推跌倒 / 128 | 106 | 126 | 75 | 82 |
| 强推全程通过 | 22 | 2 | 25 | 46 |
| 强推硬失败 | 0 | 4 | 1 | 0 |
| 强推限位回合 | 126 | 0 | 0 | 0 |

手柄版在 25 Hz 强推时相对冻结版新增 19 次跌倒、避免 12 次，原通过丢失 2 次。50 Hz 时未新增跌倒。最弱的常规项目为快速推松 15/64，紧接着是前后切换 18/64。两版在低频手柄下受推时的速度不同。本次复用相同测试集做跨编译器核验，没有新增独立样本。详见[分组数据](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/zig_summary.json)、[逐例结果](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/zig_results.json)、[评分定义](REPORT.md)。

## 卸力实测

[6 秒采样](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/fusion_manual/idle_result.json) 记录了 301 帧和 12 次总线检查，全部卸力，关节读数完整。机身倾斜约 19.9°，颈部与 HOME 最大相差 138.2°。现有服务要求启用步行前倾斜不超过 10°，关节偏差不超过 5°。离线代入测量值，假设持续回中且上一帧动作由策略自身生成。301 帧均有计算结果。头部俯仰原始目标与静止读数最大差约 176°，不是实测动作或实际写入角度。该姿势不允许直接进入步行。

## 复现

在项目根目录运行 fusion_manual/build_board.ps1 重建两端测试库并复跑。只复算统计可用 `python -B fusion_manual/audit.py --zig`。板端离线回放入口为 `python -B fusion_manual/board_test.py`，只用交互密码。输出 rows 各列依次为场景、频率、帧数、最大绝对误差、误差超阈帧数、状态差异帧数、等待帧数、故障拒写帧数。
