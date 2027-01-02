# 真机运行时与离线验证

[项目首页](../README.md) · [共享策略](../policies/README.md) · [仿真](../sim/README.md) · [源码恢复](runtime69/README.md)

本目录保存 HD1910 的 control.69 适配源码。下表区分仓库保存的测试结果与后来取得的现场观察。

| 版本 | 已有证据 | 尚未确认 |
|---|---|---|
| [q08 真机试走](Q08.md) | 一台机器人、三段手柄接管、5,961 帧行走写入，结束时确认卸力 | 实际速度、10 m 路线、倒地原因与同条件原版对比 |
| [q09 动作接入](Q09.md) | 行走加八项动作，主机模拟覆盖 20 个场景。后续有[木地板和软垫试走反馈](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/terrain/FIELD.md) | 同指令跨地面对照、逐项带载完成率与切换稳定性 |
| [Fusion m01–m03 手柄与起身制动](fusion/PROGRESS.md) | 10,450 帧板端回放 + 960 组四方仿真 + 实机手柄带载与起身末段制动验证（[部署](fusion/DEPLOY.md) / [实测](fusion/FIELD.md) / [制动](fusion/BRAKE.md)） | 完整三方同条件真机对照与电源抗脱落保护 |

[后续坐起分析](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/sit/TIGHT.md)使用 q12 的一次现场事件重建后仰过程。该记录没有覆盖完整服务验收，也不能用于估计跌倒率。

**默认构建只接受离线检查和模拟后端，不能接管硬件。** 仓库不自动安装、重启服务、开扭矩或发出运动指令。这里的 Git 提交是现场文件的事后整理，不能据此判断设备当前正在运行哪一版。

## 如何找到对应版本

每次导入都保留一份 `real/service/` 源码和对应的 [source.json](source.json)。使用完整 Git 历史和 `git log --oneline -- real/service` 查版本。需要复查旧版时可用 `git show 80d2f37:real/service/pad.rs`，无需切换现场目录。

| 版本 | 导入提交 | 相对前版的主要变化 |
|---|---|---|
| q01 | `7d2161a` | 受保护的零速度接管，保留 HOME 与卸力流程 |
| q02 | `6970951` | 将 HOME 和进入行走的姿态条件分开 |
| q03 | `540cf2f` | 上力初始化与运动写入分别计时，首次运动使用新反馈 |
| q04 | `80d2f37` | 本地手柄接管，单次 5 秒，其中末秒请求零速度 |
| q05 | `3a1c44b` | 保留 HOME 超时，取消固定的 5 秒行走上限 |
| q06 | `bd27a2e` | 区分短时关节反馈缺失与其他故障，允许特定条件下暂停最多 3 帧，暂停期间不发新目标 |
| q07 | `978c94c` | 放置时若角速度过大，暂停 HOME 写入，等待 3 个合格读数。行走阶段单独检查 |
| q08 | `c026bcd` | 恢复 control.69 的手柄、上电与行走切换流程，保留原生控制器的反馈检查与只读统计 |
| q09 | `1456149` | 手柄通过 `robot.do` 触发八项动作，增加单动作授权、撤销和分槽写入计数，沿用既有按键映射 |

上述提交记录各阶段服务源码。构建和复核请使用最新主线工具。原始文件哈希针对迁移前的本机输入，方便与现场私有目录对账。入口路径、设备绑定和模拟配置已脱敏或调整，迁移后的内容由 Git 固定。旧的实验目录名仍用于冻结键与策略 ID。

## 文件分工

- [控制器准备](prepare.py)和[适配器](overlay.py)从 [policies/night01_main](../policies/night01_main/manifest.json) 读取常量、C 源码和动作槽位，核对冻结摘要。原始实验归档于只读标签 `archive/research-20270102`（[REPORT.md](https://github.com/DesertsP/microduck_hl/blob/archive/research-20270102/research/experiment01/REPORT.md)）。
- [Fusion 手柄叠加层生成器](fusion_overlay.py) 从验证过的本地 Q12 源码目录叠加 [policies/fusion_v1](../policies/fusion_v1/README.md)、[csrc/manual](../csrc/manual/) 与 [include/microduck](../include/microduck/)，参数化生成独立的 `fusion-m02` 或 `fusion-m03` 服务源码（无硬编码个人缓存路径）。
- [运行时生成](service/adapt.py)在独立的上游源码副本中接入[状态统计](service/trial.rs)、[观测记录](service/observe.rs)、[反馈检查](service/entry.rs)和 [RPC](service/rpc.rs)。q08 和 q09 的手柄与电源逻辑从固定版本的 `robotd/src/main.rs` 提取，旧的独立 `pad.rs` 可通过 q04–q07 的提交查看。生成物位于仓库之外。
- q09 的 [RPC 入口](service/rpc.rs)沿用项目路径 `rpc.rs`，现场对应文件为 `rpc9.rs`。[动作状态](service/action.rs)跟踪手柄来源、单次授权、撤销与实际写入。[动作接入](service/handlers.py)把它接到原有动作队列和原生控制器。无需重建按键布局。
- [入口保护](service/start.rs)已移除特定机器标识并拒绝真实后端。[服务配置](service/trial.conf)仅作为版本记录保留。私有标定、设备凭据、现场日志、安装工具和板端二进制不在仓库中。

## 离线构建

准备 Linux 或 WSL、Python 3.12、Git、支持 2024 edition 的 Rust 与 rustfmt、C 工具链和上游所需的离线 Cargo 依赖。需要包含锁定提交的本地上游仓库和匹配的私有部署契约。若只核对公开策略，执行第一行即可。无需现场机器。

```sh
python3 -I -S policies/verify.py
python3 -I -S real/build.py --upstream /path/to/control69 \
  --contract /private/deployment-contract.json --out /private/q09-host --target host
```

输出目录必须尚不存在，且位于两个仓库之外。构建会把私有契约复制到那里，请勿上传。构建使用离线依赖、单个编译任务和独立目标目录。默认 `--target source` 只生成源码，`check` 做 Cargo 类型检查，`host` 生成本机程序，`arm64` 还需要目标工具链、链接器及目标 C 编译器。运动构建排除了上游音频素材，音频入口返回空曲目。没有验证音频功能。

只有持有对应版本原始私有 `start.rs` 的维护者，才可以通过 `--guard` 在私有副本里恢复原版身份校验。工具先核对文件摘要。不提供此参数时，模拟程序拒绝真实后端。构建过程不启动任何服务，也不会读取现场目录的活动配置。

## 模拟总线回归

在仓库根目录、默认无设备绑定的 Linux 本机产物上运行。使用临时目录和 Unix 套接字，不访问真机总线。

```sh
out=/private/q09-host
python3 -I -B -S real/service/fixture.py "$out/target/debug/robotd" \
  "$out/test" "$out/test/fixture.toml" \
  normal handling inclined drop1 drop5 stale continuous \
  sit_toggle crouch idle_chest ground_pick kick_left kick_right hop_stable roulade \
  overlap drop_action cancel padlost chain09 > "$out/host.jsonl"
python3 -I -B -S real/review_q09.py --rerun "$out/host.jsonl"
```

请使用本次构建的新输出路径。上面的命令使用 q09 自己的 20 个测试场景，`chain09` 已包含在 20 个场景内。核对脚本要求每种记录出现一次，检查动作槽位、计数、模拟卸力和运行时加载情况。它不执行安装包里的程序。结果见 [q09 测试明细](evidence/q09-host.csv)。

[各版模拟回归索引](mock-results.csv)按源码提交记录离线复核，保留 q06 的 14 例、q07 的 16 例和 q08 的 8 例。q06 使用包含独立构建修正的 `71abc64`。每版 `normal` 都另含 2,975 步内存回放，其余行该列留空。模拟帧数会受主机调度影响。q08 曾独立测试 `drop3`，q09 原有 20 例中没有这项，不能将各版测试合成一份覆盖率。

## 下一次更新

1. 只在开发副本修改 `real/`。保留上一版提交，刷新源文件摘要和版本说明，区分现场证据与本机构建。
2. 新策略以独立目录加入 `policies/`。变更前后用相同的仿真场景和模拟总线回归对比，保留失败案例。
3. 实机发布与 Git 推送分开进行。设备身份、板端二进制摘要、现场试验和回退结果留在私有发布记录中。
