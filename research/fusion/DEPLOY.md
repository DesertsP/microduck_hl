# Fusion 接入 duck-6376

## 现场基线

只读检查确认 ARM64、glibc 2.41、robotd 0.23.2 mdzero69-q12、50 Hz。robotctl 0.15.1 使用 API v37，服务使用 v73。查询成功不能证明切换命令兼容。systemd 已叠加 r17、studio-bus、mdzero69-q12 三份配置。保留全部配置及优先级。

现场 /opt/robot/mdzero69-q12 下六项 SHA-256 与同级工程 microduck_deploy/out/share-q12-readonly/captured/SHA256SUMS 一致。此记录只代表检查当时。

| 文件 | SHA-256 |
|---|---|
| robotd-zero | 3b9e8f75bd7419124894209b74345b987f000772a19af5f5f96795c7bd78c2ab |
| constants.bin | 3e701ad5608849635a665de130975db33573feb67e2eaabb2c196a6f5af3d437 |
| deployment-contract.json | 8ac94b3903dc8af0f75b41281fb245907c0cccf85822530ff8848c8553391f1e |
| candidate.toml | 647ada248a916dcb46e674d6b2630b299021b823c656ba3fbd644a8c2a3cb2f1 |
| walk.mdwalk | cad0451902bbebc4775fbaf3c7e9796fa74eb394fad5ebaebbfcef6edf506fb7 |
| sitstand.mdskill | 0c3cb93e6803becb5ba410ddc707fd900c0e6764085cd1db3ce35838277eb8eb |

## 本地复查

在 microduck_hl_layout 下运行 `wsl.exe -e python3 -B fusion/abi_smoke.py`。依赖 WSL GCC、nm 和首轮试机 crosscc。脚本校验封版、G37 增益来源和参数表，临时分库构建，结束清理。主机检查两个 duck_check、接管拒写、坐立缺许可拒写、未初始化交接拒绝。ARM64 只检查 ELF 和导出符号。sit 有五条冻结浮点常量作为条件的编译警告。未改封版。没有执行 ARM 代码、正常动作闭环或三方验收。

## 接入顺序

1. 从 Q12 归档的 native_walk.rs 核对现有映射并找齐对应服务源码。real/source.json 仅到 Q09。Q12 旧入口 duck_step 缺少任务上下文，换 walk.mdwalk 无法激活 Fusion。另建版本目录和独立二进制，保留 Q12 原件。隔离两个库的同名符号，静态链接时分别加前缀。固定源码、参数、增益、契约、工具链及二进制摘要。
2. 先做无总线回放。加载后调用 walk.tune 一次，使用 v2/g37/original/lock.json 的 sources.merged[1]。每个控制周期输入 61 个 double，输出 14 轴，嘴部独立。walk.task_r 的 flags 来自实时健康与许可，bits、task、seq 来自真实上层事件。序号只在新包时递增。手柄松开、超时、撤销、接管、任务变更分别测。不要照搬仿真固定标志或每帧伪造新包。返回 1 等待、2 故障均拒写，故障锁定。保留原限位和停止链。
3. 坐立独立分配 4096 个 double，与运动状态隔离。按 [chain.c](chain.c) 核对 duck_action、完成判定、brake_transfer 和历史初始化。检查交接返回值，失败拒绝继续。单测中断、反复按键与长按保持。首轮仅开放手动 walk，关闭自动起身、续行和坐立。该范围无法验证完整 Fusion 收益。
4. 板端先运行不访问舵机的独立回放程序。逐帧比较主机与板端动作、状态、拒写原因，记录耗时分位数、最大值和超期次数。20 ms 是完整周期预算。经过模拟服务后再核对真实调度、传感器和总线开销。按 [实验约定](../AGENTS.md) 配对原版 ONNX、Q12 和 Fusion，缺失项单列。
5. 现场有人防护、可物理断电、手柄回中且确认卸力后才临时切换。先验证停止、卸力和回滚，再做受保护零速与短步。异常时停止试验，确认支撑和卸力后撤销本次新增覆盖，恢复 Q12，复核进程路径、配置、策略槽与健康。禁止承重时重启。后退、坐起、跌倒恢复分开评估，参见 [盲测风险](REPORT.md)。
