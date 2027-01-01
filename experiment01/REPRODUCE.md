# 实验交付包与离线复核

要在新克隆中直接运行物理仿真，请先看[便携入口](../repro/README.md)。以下步骤用于复核历史研究和归档。

从仓库根目录操作，使用 Windows x64，CPython 3.12.9，保留 Git 的 LF。以下流程不需要机器人。先读 [验收计划](FINAL_PROTOCOL.md) 和 [冻结记录](FROZEN.json)。原挑战的绝对截止和写入保护保留，重放历史证据不启动新物理回合。保留原分支 `experiment/night01` 和 `night01/frozen`，从包含报告、测试向量和归档的新提交复核。

## 1. 可信根与输入

当前目录和 Python 包名为 `experiment01`。原始清单、实验登记表、历史命令和回执保留旧名称。复用旧命令时，将目录前缀 `night01/` 和模块前缀 `night01.` 分别换成 `experiment01/` 和 `experiment01.`。冻结包 `night01_main`、分支名与标签保持不变。以下 Git 命令比较迁移后的提交与原始标签。

校验器按旧清单定位新目录，先在内存中还原 15 个 Python 文件中的路径和模块名前缀，再逐项比对原 SHA-256。控制器、参数、评分逻辑和原始冻结清单均未修改。

~~~powershell
git show --no-patch --format=fuller night01/frozen
git diff --exit-code night01/frozen:night01/release HEAD:experiment01/release
git diff --exit-code night01/frozen:night01/FROZEN.json HEAD:experiment01/FROZEN.json
python -I -S experiment01/review/verify.py
~~~

[只读核验](review/verify.py) 只用标准库。校验披露文件指向的锁、206 份固定输入、候选源码和常量。对 Git 转为 LF 的文本，在内存中用 [换行索引](evidence/frozen_eol.json) 恢复原换行后核对冻结时的逐字节摘要。锁内另有 LF 摘要时也要一致。二进制必须一致。披露后的调度重建使用公开记录，不读取任何隐藏目录。首次登记提交的父节点为 331cdb0，原登记承诺与 [pins](pins.json) 一致。清单及本地封存用于核对内容，不能独立证明执行主机从未读过某个文件。

## 2. 独立 C 包

交付 [controller.c](release/night01_main/controller.c)、[constants.bin](release/night01_main/constants.bin)、[manifest.json](release/night01_main/manifest.json)。常量 3,837,565 个 little-endian binary64，占 30,700,520 B。每台机器单独分配 4096 个 double 状态，复位清零。无网络、时钟、随机数、磁盘与推理接口。只使用 C 数学和内存操作。不同编译器或架构需重新验证数值，禁止 fast-math。使用本地可信的 TCC 工具链，令环境变量 DUCK_CC 指向 tcc.exe 的绝对路径。编译器本身不随包分发，原文件摘要见冻结清单。

~~~powershell
$pkg = 'experiment01/release/night01_main'
$lock = Get-Content experiment01/FROZEN.json -Raw | ConvertFrom-Json
if ((Get-FileHash -Algorithm SHA256 -LiteralPath $env:DUCK_CC).Hash -ne $lock.compiler_sha256) {throw 'compiler mismatch'}
$build = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString()))
$dll = Join-Path $build.FullName 'native.dll'
& $env:DUCK_CC -shared -o $dll "$pkg/controller.c"
if ($LASTEXITCODE) {throw 'C build failed'}
python -m experiment01.checkpoint restore native01
python -I -S experiment01/isolated.py $pkg $dll runs/nativecheckFinal
~~~

[独立复核](isolated.py) 每条向量从同一初态跑两次，核对逐轴输出、阶段、锁止原因、异常值处理与常量不变性，要求最大差不超过 1e−5 rad。向量是独立测试输入，包含期望输出以供断言，决策函数只能获得当前 61 维观测、固定参数、当前状态和联锁位。该程序不运行物理模型，不需要 NumPy、ONNX Runtime、MuJoCo 或原模型。测试向量离线生成过程见 [parity.py](parity.py)。

### 调用契约

- 先查长度与摘要，`duck_check(p,n)` 须返回 1。参数只读。每个独立回合调用 `duck_reset(s)`。50 Hz 更新，输入 `double o[61]`、输出 `double u[14]`。0–2 角速度，3–5 重力方向，6–19 相对 home 的关节角，20–33 角速度，34–47 前帧 raw，48–50 机身 vx、vy、偏航速率。头身扩展和保留值在 walk 对照中为零。角度单位 rad，线速度 m/s。所有帧都要提供完整反馈。
- 步态与起身用 `duck_step(p,s,o,u,flags)`。健康位按 1、2、4、8、16 分别表示新鲜、全轴、校验、写入及周期正常。另有起身授权 32、净空 64。模拟器的 `control` 包装固定传健康位，不能代替实际联锁。主动倒地恢复须持续满足许可和净空；等待期间不可据旧目标继续写入。进入恢复后失败会锁定，最多一次尝试。恢复到静止后另行评估交接。
- 单次动作用 `duck_action(p,s,o,u,flags,slot)`。1–8 顺序按清单，9 为承重坐姿独立起立，须满足健康、净空及 128 单次授权。查询 `duck_finished(s)`，完成标志只代表时序走完，仍须独立验平衡。不得用复位绕过保护。控制器不会感知障碍是否已经清除。
- 两个入口的返回值 0 表示输出有效，1 等待禁写，2 锁定禁写。不要把禁写当零角度指令。用 `duck_profile(slot,profile)` 得到动作倍率、头和腿目标滤波系数，walk 为槽 0。crouch 为 0.8/0.5/0.7，其余代码槽为 1/1/1。保存前帧 raw，物理请求先 home 加倍率乘 raw，再对照上一帧未裁剪请求做 EMA，首帧直通。头部轴 5–8。请求超限按硬失败处理，另存保护后目标。代码内部有 20 mrad 余量和增量约束，和下游保护分开。
- 实现来源见 [谱系](CONTROLLER_EVOLUTION.md)。步态包含用原版离线观测及扰动查询辨识的局部分区仿射律，按当前测量查最近工作点，叠加有界姿态反馈、移重、转向与收步逻辑。技能使用姿态、相位、插值和局部反馈。没有从 ONNX 提取网络权重。运行期无在线训练或跨个体参数继承。独立物理站姿、固定负对照及失败分支另列，不能把完整包称为完全没有教师数据的方案。

## 3. 复核同一份盲测

~~~powershell
python -m experiment01.checkpoint restore formal01
python -I -S experiment01/review/verify.py --results --archives
~~~

[checkpoint.py](checkpoint.py) 默认为已有文件验摘要，仅补缺失文件，同名不同内容会拒绝。归档包含逐场景设计、逐策略统计和部分完整诊断。完整目标矩阵和其余 .npz 仅存于试验主机 runs/official01。核对完整本地矩阵可在含锁定依赖的环境下调用 suite.check_trace，按每行 file 定位 traces 子目录。每个文件先存 ticks×14 个小端 float64 请求，后附按索引递增的 uint32 和 float64 替换项。逐步替换即可还原保护后矩阵。每行有两套摘要。只持有摘要无法还原帧数据。

完整统计分析环境使用 `uv sync --frozen --offline`，需已有锁定依赖缓存。原依赖为 NumPy 2.5.5、MuJoCo 4.2.0、ONNX Runtime 1.32.0。要复算统计报告，在独立副本将已恢复的 runs/official01 复制成未使用的新批次名（例如 runs/review01），再执行下列命令。脚本对新批次使用开发标题，数据口径相同。原报告和归档保持不变。

~~~powershell
.venv/Scripts/python -m experiment01.gait_report review01
.venv/Scripts/python -m experiment01.action_report review01
~~~

原始模拟命令、种子范围与版本见 [登记表](EXPERIMENT_REGISTRY.csv) 和 [回执目录](receipts)。完整物理复现实验还需要本地授权的 [锁定资产](../assets.lock.json)、[原技能文件](evidence/skills.json) 及同级 microduck_first_trial/runtime69 的对应模型目录。仿真与独立 C 运行依赖不同。绝对截止后原 runner 会拒绝再模拟。若另行授权复现实验，须使用独立副本的新实验时钟和输出名，使用原冻结包及已披露 design.json，不重复登记或揭盲，按新的复现实验单列。

## 4. 重演正式步态中的已存观测

在上面编译出的 DLL 和已恢复 formal01 旁运行以下标准库脚本。

~~~powershell
python -I -S experiment01/review/replay_walk.py $dll
~~~

[脚本](review/replay_walk.py) 先验诊断原文件摘要和常量，逐帧只重放当时传感器和当时已生效的指令，上一帧 raw 用新构建自己的输出，检查引擎 float32 接口的 14 轴和最终状态、原因。默认只读仓库可恢复的 22 条 walk 记录。原主机加 `--local` 读取全部 262 条，合计 1,066,598 帧。两者都是已留存的诊断子集，不能据此补算缺失的状态轨迹。见 [本地结果](evidence/native_walk_replay.json)。

## 5. 交互页

从当前版本直接打开 [REVIEW.html](REVIEW.html)，页面不需要网络或本地服务。四个页签分别提供逐任务对照、动作与恢复、配重和驱动比较、末段姿态与脚底载荷。恢复 formal01 后可在独立副本运行 `python -m experiment01.review.dashboard` 由已归档的七份诊断和提交的统计文件重建页面。该命令只生成副本中的 REVIEW.html，不启动物理回合。

## 6. 从干净提交全流程检查

从仓库根目录配置前述 DUCK_CC 后，执行 `python -I -S experiment01/review/clean.py`。脚本只读取本地 Git 提交，在临时空目录解包并恢复正式归档与向量，校验所有归档成员，独立编译、回放并核对交互页。无物理模拟。首次测试发现 FINAL_PROTOCOL.md 三个 CRLF 位置被 Git 规范化，归档校验辅助脚本已在 7046b64 修正，冻结文件和锁未改。70 个文本文件的 5,274 处换行位置只用于内存重构，全部比对原始 SHA-256。

[7046b64 实测](evidence/clean_restore.json) 验过 206 个输入、37,376 个场景、89,600 条结果与当时 1,002 个 gzip 成员，重建页面逐字节一致。22 条独立向量精度与空闲桌面一致，22 个可恢复的步态诊断共 80,430 帧，原接口逐帧最大差 0。并发时独立向量 27,236 次调用墙钟 P99 71.5 µs，最坏 31.8156 ms，4 次超过 20 ms，线程周期峰值 428,423。调度、缺页和其他进程均可能影响，无法据该测量分离原因。

## 7. 揭盲后研究仅作诊断

此分支以 [rescue_choice.json](review/rescue_choice.json) 锁定的单一 8 号为独立研究对象，随原冻结包保留，不能替换正式成绩。开发时实用源见 [rescue_study.c](review/rescue_study.c)。该文件包含测试入口和消融，不是新的发布包。它在原控制器副本后追加反馈常量、选择函数和研究代码。使用原 `constants.bin`，代码不读 ONNX。在临时目录里按第 2 节改用这一份源编译到一个新 DLL。仅验证器可用 4 参数 `test8`，它按健康帧假设测试。携带联锁位的 C 接口为 `assist(p,s,o,u,flags,8)`。此研究入口未经板端适配和独立实机验证。

恢复 `h33` 至 `h37` 后，`python -m experiment01.review.rescue_report` 可以在没有旧文件 experiment01/evidence/rescue.csv 的独立副本重新生成该 CSV。h33 含 6×66×66 个 double 的二阶矩，行列依次为常数 1、51 个观测量、14 个教师输出。训练正则和 6×52×14 系数见 [辨识代码](review/rescue_fit.py)。本机复核过在源副本末尾追加仅供检查的表地址访问函数，用同一 TCC 编译后读回 34,944 字节，与 coeff.bin 逐字节一致。验证使用前已经完成研究版本选择。不得将新验证集作为新的调参面板。

[实验总表](EXPERIMENT_REGISTRY.csv) 用 `python -I -S experiment01/review/index_check.py` 核对索引、回执和主记录归档关系，原主机加 `--local` 对照本地首要记录 SHA-256 和 Git 提交。使用第 3 节的 --archives 验证每个归档成员的实际内容。历史 local01 单独用 gzip 解压 [文件](evidence/local01.jsonl.gz)，核对登记表中解压后的摘要。

## 8. 从归档核对两份补充分析

在保留 LF 的项目副本根目录执行以下命令。仅依赖标准库，使用临时目录，不启动仿真，不需要本机 runs 目录。该检查与第 6 节编译控制器的检查彼此独立。

~~~powershell
python -I -S experiment01/review/delivery.py
~~~

[程序](review/delivery.py) 从 formal01 的压缩统计复算 [V2](V2_COMPARISON.md)，从 h34–h37 恢复研究记录，逐组核对测试个体、条件标识、时延、命令及配置覆盖，汇总跌倒，再重建[研究分组表](evidence/rescue.csv)。两份输出均按字节比对。只有在原主机另行运行 `python -I -S experiment01/review/index_check.py --local` 才会核对仅保存在本机的主记录。链接检查只查本地文件目标，不访问网络。

[486d647 干净复核](evidence/clean_final.json) 从 Git 临时导出并校验 206 个输入、37,376 个场景、89,600 条策略记录与 1,027 个压缩成员。1,027 是清单逐项之和，允许不同检查点保留同一文件。交互页逐字节一致。22 条向量两遍共 27,236 次调用，最大误差 1.06×10⁻⁷ rad，P99 52.8 µs，最大 197.1 µs。另回放 80,430 帧存档观测，最大差 0。桌面结果保留第 6 节并发超时记录。

[最终补充复核回执](evidence/analysis_final.json) 对应 46acd58，包含无 runs 的 Git 导出、原主机本地核验及两份输出摘要。f848d1b 的索引工具要求 runs 路径下已有解压后的摘要，干净复核请使用 46acd58 或之后的交付版本。
