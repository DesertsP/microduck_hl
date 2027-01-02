# 主线程复现与接口

## 入口

- 工作树为 `microduck_hl_impulse`，分支为 `research/impulse`。基点 123fc74。唯一冻结提交 85ba5d3。主线程应以 [冻结清单](frozen/lock.json) 和 [完整源码](frozen/impulse.c) 复核，禁止再将该文件拼接到另一个 merged.c 后面。文件前半已经包含父版。参数、常量文件和运行时入口必须同时核对。
- 提交 85ba5d3 的 `impulse.c` 为 6,461,379 字节，SHA256 为 `6432de7fb28091ea052fed072787d78f232ae82f9b672eaf8ce325c86d860dfe`。只做纯 C 运行时声明，研发使用了 RL 示范和 MuJoCo 反馈。没有随仓库分发 ONNX、真机日志或设备凭据。
- 验收先看冻结报告。常规轨原判、全身轨、回归以及联锁必须分开读。有否决项时只归档研究分支，不能把全身续算改成常规原判或用净收益抵消新增跌倒。未核对真机服务、板载预算或有效安全区域，不批准上线。

## 只读快检

在工作树根目录或交付压缩包解开后的根目录运行。前两项只依赖 Python 3.10 以上的标准库，不启动仿真。最后一项用 Node.js 遍历界面筛选、案例与逐帧显示逻辑。它不检查实际浏览器排版。归档内仅含 impulse 专项目录，完整仿真和重新编译仍需 123fc74 工作树中的其他源文件、对应运行环境与外部授权模型。

```powershell
python -B impulse/audit.py
python -B impulse/audit_extra.py
node impulse/panel_test.js impulse/evidence/blind/review.html
```

第一项显示 evidence integrity OK 和 zero-new-fall gate FAILED，分别表示证据核对一致和冻结候选被否决。第二项核对延时、加密冲量、邻域、连续服务、二次受推及关键反例文件。不能用退出码成功代替控制器验收。

## 离线命令

在此工作树根目录执行 PowerShell。使用现有锁定仿真环境。带 execution 的验收要求在同级的 `microduck_heuristic/local/model/policy.onnx` 提供已授权模型。脚本在加载前校验摘要，seed-v5 不兼容此锁定身份。脚本不连接设备。

```powershell
$py = "..\microduck_hl_v2\sim\.venv\Scripts\python.exe"
$env:PYTHONUTF8 = "1"
& $py -B -c "from impulse.finalsuite import restore,contracts; s=restore(); print(contracts(s))"
& $py -B -u -m impulse.finalsuite all audit01
& $py -B -u -m impulse.results audit01
```

需另选未存在的运行前缀以免覆盖原始试验。脚本按 core、task、teacher、q09、regression、fault、tails 的顺序写入独立目录。可用逗号分隔阶段名重跑尚未生成的阶段。主组约 3.6 万条全长双轨仿真，另有三方对照和独立服务测试。查看 `impulse/evidence/audit01/review.html`、`summary.json`、`exceptions.json`、`scenes.csv`、`traces/index.json` 与同前缀各目录。results 会校验原始行、冻结指纹和精选回放。不要对已有冻结目录再次执行 freeze。

## C 接口

1. 沿用项目原 constants.bin，使用 `duck_check` 核对。调用 `tune` 一次传入 lock.json 的 12 个 double，保持不变。每个实例独占初始清零的 4,096 个 double。控制周期 20 ms，观测 61 个 double，输出 14 个相对 home 的目标。健康状态、工作空间与任务有效性由受信上层提供。
2. `adaptive` 为原 G37 + RR01。`candidate` 用于无起身权限的离线步行比较。完整服务使用 `task_r(p,s,o,u,flags,bits,token,sequence)`，一个周期只调用一个入口。所有非零返回都禁止写入，拒写和锁止不能继续发送当前输出缓存。仿真在拒写后保持最后已交付目标，不代表实际总线失联的动作。
3. 低五个健康位分别表示传感器新鲜、轴齐全、校验、可写和时限有效。32 为单次起身授权，64 为起身空间净空。必须持续提供符合阶段要求的许可。重新进入运动需授权及净空仍有效，同时满足任务层条件。任务路径位与起身净空位独立。
4. 任务位的 1 与 2 互斥，分别为手柄与自主任务。4 表示当前包仍新鲜，8 为续行路径净空，16 已定位，32 已重规划，64 停止，128 取消，256 外部接管，512 原任务仍有效。token 为非零任务标识，sequence 应由上层提供严格递增且未过期的序号。禁止以刷新缓存序号代替实时指令。调用者负责真实时间戳、位姿和路线的可信性。没有实现真实定位和导航服务。
5. 任务更换和失效会阻断旧任务自动恢复。接管或健康异常锁止。再次跌倒不得自动重试。不能通过清空运行状态消除故障。起身末段平衡补偿在原有 RISE 内执行，使用原斜率和权限检查。受控续行时手柄以新机身坐标渐进执行，新自动路线限速。立即把停止请求解释为零速度，物理制动仍需要时间。

## 可复查实现

[步态估计](danger.c)、[脚部运动](lead.c)、[方向反馈](predict.c)、[落点与支撑](stride.c)、[保护](shield.c)、[起身末段](rise_step.c) 及 [任务状态机模板](rejoin.c) 经构建器生成，审查实际行为以冻结 C 为准。生成入口是 [seal.selected](seal.py)，可离线重新生成并比对哈希。源模板内有研发参数，只有 [delivery](delivery.py) 和 [seal](seal.py) 确定最终包含和剔除的分支。早期实验快照目录以其设计和源摘要为准，不用后续模板回推当时的精确行为。
