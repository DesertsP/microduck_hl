# 真机运行时与离线验证

[项目首页](../README.md) · [共享策略](../policies/README.md) · [仿真](../sim/README.md) · [源码恢复](runtime69/README.md)

本目录保存 HD1910 的 control.69 适配源码。**默认构建只接受离线检查和模拟后端，不能接管硬件。** 仓库不自动安装、重启服务、开扭矩或发出运动指令。这里的 Git 提交是现场文件的事后整理，不能据此判断设备当前正在运行哪一版。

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

上述提交记录各阶段服务源码。构建和复核请使用最新主线工具。原始文件哈希针对迁移前的本机输入，方便与现场私有目录对账。入口路径、设备绑定和模拟配置已脱敏或调整，迁移后的内容由 Git 固定。旧的实验目录名仍用于冻结键与策略 ID。

## 文件分工

- [控制器准备](prepare.py)和[适配器](overlay.py)从 [policies/night01_main](../policies/night01_main/manifest.json) 读取常量、C 源码和动作槽位，核对冻结摘要。原始实验仍从 [experiment01](../experiment01/REPORT.md) 复核。
- [运行时生成](service/adapt.py)在独立的上游源码副本中接入[状态统计](service/trial.rs)、[观测记录](service/observe.rs)、[反馈检查](service/entry.rs)和 [RPC](service/rpc.rs)。q08 手柄与电源逻辑从固定版本的 `robotd/src/main.rs` 提取，旧的独立 `pad.rs` 可通过 q04–q07 的提交查看。生成物位于仓库之外。
- [入口保护](service/start.rs)已移除特定机器标识并拒绝真实后端。[服务配置](service/trial.conf)仅作为版本记录保留。私有标定、设备凭据、现场日志、安装工具和板端二进制不在仓库中。

## 离线构建

准备 Linux 或 WSL、Python 3.12、Git、支持 2024 edition 的 Rust 与 rustfmt、C 工具链和上游所需的离线 Cargo 依赖。需要包含锁定提交的本地上游仓库和匹配的私有部署契约。若只核对公开策略，执行第一行即可。无需现场机器。

```sh
python3 -I -S policies/verify.py
python3 -I -S real/build.py --upstream /path/to/control69 \
  --contract /private/deployment-contract.json --out /private/q08-host --target host
```

输出目录必须尚不存在，且位于两个仓库之外。构建会把私有契约复制到那里，请勿上传。构建使用离线依赖、单个编译任务和独立目标目录。默认 `--target source` 只生成源码，`check` 做 Cargo 类型检查，`host` 生成本机程序，`arm64` 还需要目标工具链、链接器及目标 C 编译器。运动构建排除了上游音频素材，音频入口返回空曲目。没有验证音频功能。

只有持有对应版本原始私有 `start.rs` 的维护者，才可以通过 `--guard` 在私有副本里恢复原版身份校验。工具先核对文件摘要。不提供此参数时，模拟程序拒绝真实后端。构建过程不启动任何服务，也不会读取现场目录的活动配置。

## 模拟总线回归

在仓库根目录、默认无设备绑定的 Linux 本机产物上运行。使用临时目录和 Unix 套接字，不访问真机总线。

```sh
out=/private/q08-host
python3 -I -B -S real/service/fixture.py "$out/target/debug/robotd" \
  "$out/test" "$out/test/fixture.toml" \
  normal handling inclined drop1 drop3 drop5 stale continuous
```

本次整理在 WSL Ubuntu x86_64 重新构建 q08，以上 [8 个模拟场景](service/fixture.py)全部通过。覆盖常规手柄流程、搬动、倾斜、连续丢失 1 / 3 / 5 次反馈、输入过期和持续控制。8 例退出时都确认模拟扭矩关闭。q06 与 q07 也分别通过了各自的 14 和 16 个模拟场景。各版的行为与断言有变化，不能把不同版本的结果合计为 q08 的覆盖率。

[逐例记录](mock-results.csv)列出此次离线验证的源码提交、模拟行走帧、退出时卸力确认和 ONNX Runtime 加载检查。每版的 `normal` 另执行 2,975 步离线检查，其余行该列留空。q06 使用加入独立构建修正的 `71abc64`。模拟帧数会受主机调度影响，不用作实时性保证。

`drop5` 检查能否继续控制，只有 `drop1` 和 `drop3` 明确断言短暂缺失期间没有违规写入。`stale` 检查输入中断约 0.92 秒后，前向应用速度的绝对值低于 0.01 m/s，模拟反馈仍显示已上力。该例未检查横移和转向。请区分停止移动、卸力和保持锁定。模拟测试没有验证蓝牙设备身份、真实总线时延、带载稳定性或自主起身。九个策略槽位可加载也不代表手柄开放全部动作。

## 下一次更新

1. 只在开发副本修改 `real/`。保留上一版提交，刷新源文件摘要和版本说明，区分现场证据与本机构建。
2. 新策略以独立目录加入 `policies/`。变更前后用相同的仿真场景和模拟总线回归对比，保留失败案例。
3. 实机发布与 Git 推送分开进行。设备身份、板端二进制摘要、现场试验和回退结果留在私有发布记录中。
