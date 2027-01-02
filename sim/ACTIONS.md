# 逐项模拟动作和跌倒起身

从已克隆仓库的根目录执行。首次运行需联网安装依赖。每次调用都以当前参数重建物理场景和控制器状态，在本机计算新轨迹。动作、起身及坐姿初态的生成均无需神经网络。正式验收以[原报告](../research/experiment01/REPORT.md)为准。

## 两种观看方式

**一次看一个动作。** 例如观察右脚踢球、前倒起身，或以四分之一速度观察起跳和落地。

```sh
uv run --project sim --locked python -m sim --task kick_right --view
uv run --project sim --locked python -m sim --task rise_front --view
uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25
```

在 MuJoCo 桌面窗口中拖动调整视角，关闭窗口退出。去掉 `--view` 就只计算和打印 JSON。没有桌面时也可以逐个仿真。默认正常速度，`--rate` 支持 0.25、0.5、1、2，仅调整回放速度。控制频率始终为 50 Hz。

**一次生成整套本地回放。** 运行下面的第一条命令，等它打印 `index.html` 的路径，用浏览器打开。可以点选 13 项标称演示和一个指定翻滚工况、拖动进度条、调速、打开每项的完整 JSON。第二条命令演示单独导出 MP4。

```sh
uv run --project sim --locked --extra video python -m sim.gallery
uv run --project sim --locked --extra video python -m sim --task rise_left --video runs/rise_left.mp4
```

- 回放页默认写入 `runs/gallery/`，再次运行自动选择新目录。也可以传 `--output runs/demo` 指定尚不存在的目录。单独导出视频同样要求目标文件不存在。
- 生成视频会安装 Pillow、imageio-ffmpeg。MuJoCo 需要可用的 OpenGL 渲染环境。无桌面的 Linux 主机如已支持 EGL，可在命令前加 `MUJOCO_GL=egl`。普通数值仿真无需视频依赖。回放使用本地相对路径，移动时请保留整个目录。
- 画面来自仿真完成后保存于内存的真实关节和机身姿态。踢球时以橙色显示同一物理球体，随球的位置拉远镜头。文件末尾额外停留约一秒。仓库内提供首页 GIF，MP4 和完整逐帧轨迹留在本地。

## 重建首页动图

[首页可视化](../README.md#仿真可视化)和[局限章节的翻滚对照](../README.md#目前的局限)合计 5 组、18 个独立回合。[拼图脚本](montage.py)直接用仿真器的关节和机身状态渲染每个视角。所有格子展示的是本次回合的汇总指标。进度条按各自时长变化，短回合停留在最后一个实测姿态。图中的并列回合没有共享控制器状态，不能用来判断动作之间的交接。

从仓库根目录运行。前两条命令分别生成全部五组和单独一组，第三条重建[直行对照](../README.md#直行对照)。每次请指定新目录或新文件，保留已有结果。

```sh
uv run --project sim --locked --extra video python -m sim.montage runs/panels
uv run --project sim --locked --extra video python -m sim.montage runs/roll-only --group roll
uv run --project sim --locked --extra video python -m sim.preview runs/walk.gif
```

| `--group` | 从左至右、从上至下 | 如何读数 |
|---|---|---|
| [skills](../docs/sim/skills.gif) | 左踢、右踢、低头触达、小跳 | 球的水平峰值速度、喙尖最低高度、双脚连续离地时长。未模拟抓取 |
| [steering](../docs/sim/steering.gif) | 后退、左移、逆时针转向、左弧线 | 4 秒指令期间机身坐标系内累计位移或展开航向变化，收步单独计分 |
| [posture](../docs/sim/posture.gif) | 坐立、承重起立、下蹲、胸部律动 | 下沉深度、初态承重帧数、下蹲深度、俯仰角范围 |
| [recovery](../docs/sim/recovery.gif) | 前倒、后倒、左倒、右倒 | 末秒最大倾角。起身使用 `floor` 模式并检查 `confirmed` |
| [roll](../docs/sim/roll.gif) | 标称机、`r023296` | 同一固定机位，按俯仰角展开后的净变化读数，成败还要看恢复和保护 |

控制与计分均使用 50 Hz 的完整记录。翻滚按每两帧、其余组按每四帧采样，另保留末帧。要观察小跳 60 ms 内的全部控制帧，用 `uv run --project sim --locked python -m sim --task hop_stable --view --rate 0.25` 慢放。

渲染器输出轨迹摘要，核对通过或失败的预期，并对编号案例核验归档摘要与判定。若跨平台出现偏差，先用 `--task` 或 `--case` 查看本机结果。重复渲染时 GIF 的调色和像素可能略有差异，复核时请比较轨迹与判定。

## 动作清单

把命令中的 `--task` 值换成下表的名字即可。用 `--case` 代替 `--task` 则可复算指定的历史工况。示例编号固定了个体、地面、初始姿态、扰动和时序。`--task` 的标称机使用种子 0，与右栏的指定案例是不同工况。

| 任务名 | 要观察的动作与指标 | 指定工况 |
|---|---|---|
| `sitstand` | 坐下、承重、起立。看 `effect.depth` 和 `effect.loaded` | `r017920` |
| `crouch` | 下蹲并恢复原高度。看深度与持续帧数 | `r018688` |
| `idle_chest` | 胸部律动。看俯仰范围和周期数 | `r019456` |
| `ground_pick` | 喙尖伸到低处目标区并恢复。只评触达，`grasp: null` 表示未测试实际抓取 | `r020224` |
| `kick_left` | 左脚击球。看触球帧、球速、方向和踢后平衡 | `r020992` |
| `kick_right` | 右脚击球。检查实际接触脚和球的前移距离 | `r021760` |
| `hop_stable` | 双脚同时离地再落地。看连续离地帧数、净空和末段平衡 | `r022528` |
| `roulade` | 向前翻转。看累计转角、倒置、角速度积分与恢复 | `r023296` |
| `from_seated` | 用独立准备动作建立承重坐姿，第 151 帧切换控制器，保留物理状态。看初态资格 `eligible` 及站稳情况 | `r024064` |
| `rise_front` | 从俯卧起身 | `r027136` |
| `rise_back` | 从仰卧起身 | `r027904` |
| `rise_left` | 从左侧卧起身 | `r028672` |
| `rise_right` | 从右侧卧起身 | `r029440` |

**对照翻滚的成功与失败。** Windows 标称机转过约 271.6°，未过翻转和末段平衡两项。指定工况 `r023296` 转过约 360.1° 并站稳。下面两条命令使用相同的冻结控制器。回放页保留两个工况。

```sh
uv run --project sim --locked python -m sim --task roulade --view --rate 0.5
uv run --project sim --locked python -m sim --case r023296 --view --rate 0.5
```

## 换机器、施加扰动和触发保护

```sh
uv run --project sim --locked python -m sim --list
uv run --project sim --locked python -m sim --task kick_left --seed 73 --world LLegWeak
uv run --project sim --locked python -m sim --task rise_back --seed 73 --mode push5 --view
uv run --project sim --locked python -m sim --task rise_right --mode block --view
uv run --project sim --locked python -m sim --task rise_left --mode release --view
```

- 对本页任务，`--seed` 为正整数时按原试验设定由 `seed % 4` 决定随机化族。可用 `--world` 再叠加舵机差异、低压、发热、抖动等干扰。默认的 `nominal` 表示不叠加额外干扰，正种子仍会随机化。未纳入正式设计的组合只作探索。
- 四向起身默认从地面 `floor` 开始。`lift` 从略高位置释放，`push1/3/5/7` 从站立开始短时受力。推力未必造成跌倒。`block` 持续撤销空间许可，`release` 前 90 帧撤销，`interrupted` 在执行中撤销。这里用联锁信号模拟障碍状态，不构造实体障碍物。
- `missing`、`stale`、`write`、`checksum`、`deadline` 分别模拟缺轴、过期反馈、写失败、校验错误和超时。遇到阻挡时等待或锁止可能符合保护预期，但不算成功起身。查看 `started`、`held`、`phase_ticks`、`reason` 和 `lock_tick`，不要只看最终朝向。
- 顶层 `passed` 与 `--require-pass` 使用相同判据。普通动作用 `results.code.success`。起身用 `confirmed`，需物理达标且控制器到达恢复确认阶段 6。阶段 7 为保护锁止。原始 `success` 保留物理判定。距离为米、速度为米每秒、角度为度。归档工况的 `--require-exact` 独立比较轨迹摘要及判定，已知失败也可以精确复现。

## 复核方法与实测

```sh
uv run --project sim --locked python -m sim.action_check --exact
uv run --project sim --locked python -m sim.action_check --extended --jobs 2 --exact
uv run --project sim --locked python -m sim.action_check --all --jobs 7 --exact
```

三种检查先对 13 个标称动作验证姿态采集、踢球轨迹和跨任务复位，再分别复算 24、148 或 19,456 个已披露场景。快速集含 11 个已知失败例，扩展集覆盖技能与各正式干扰组合、四个方向与全部 14 种起身模式。全量检查占用较多 CPU，`--jobs` 默认 1。只有在所有控制决策结束后才读取原始分数。任何判定差异都会返回非零，`--exact` 另要求轨迹和可比指标一致。

| Windows x64，Python 3.12.9，MuJoCo 4.2.0，TinyCC | 数量 | 复算结果 |
|---|---:|---|
| 8 个技能和承重坐姿起立，每项 1,024 例 | 9,216 | 全部轨迹摘要、判定和可比指标一致 |
| 四向起身，每个方向 2,560 例 | 10,240 | 全部轨迹摘要、判定和可比指标一致 |

复现一致率与动作成功率分别统计。13 个标称动作中 12 项通过，翻滚失败。这组演示没有用来评估泛化。不同平台浮点行为可能改变轨迹和结局。正式批次与统计见[原始结果](../research/experiment01/REPORT.md)。

在 WSL Ubuntu 24.04、系统 Python 3.12.3、MuJoCo 4.2.0 和 Zig 0.14.1 下，标称结果同为 12/13，快速集 24/24 项判定一致，轨迹摘要 0/24 一致。使用 `python -m sim.action_check` 只要求判定一致。坐姿准备阶段的轨迹摘要属于精确对照，初态资格属于判定。Linux 另用 EGL 验证了右脚踢球视频。Windows 验证了交互窗口、14 个片段的 MP4 解码、Chrome 本地回放与半速切换。

## 代码与参数来源

[动作入口](actions.py) 调用冻结包的 `duck_action` 和 `duck_step`，通过[试验接口](../research/experiment01/fixture.h) 传递动作编号、状态和联锁信号。所有动作与起身都调用同一个 [C 控制器](../policies/night01_main/controller.c)，只在仿真层为起身增加全身地面碰撞，为技能增加球和独立观测通道。控制器读不到仿真评分或接触真值。

[适配器生成程序](action_sync.py) 从锁定的试验文件抽取物理、计时、保护和计分逻辑。执行 `uv run --project sim --locked python -m sim.action_sync` 可检查一致性。初态文件 `sim/seat.bin` 是原试验 `load3-2` 的静态反馈系数，来自 `gains01sitstand/m3.npz` 和冻结坐姿参数。只在 `from_seated` 的前 150 帧使用，切换时清零控制器私有状态，保留世界、传感器历史和电机队列。[导出程序](export_seat.py) 供维护者溯源，独立运行已包含所需常量。技能和起身不接收 `--model`，完整机器人服务和手柄压力套件不在本入口范围内。
